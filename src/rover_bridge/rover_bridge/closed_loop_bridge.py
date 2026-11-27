"""507 ULV closed-loop bridge. Replaces cmd_vel_bridge; run only one of them.

The control logic is in drive_controller.py, which this node imports.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32MultiArray, String
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster
from dataclasses import fields
import serial
import threading
import time
import math

from rover_bridge.drive_controller import DriveConfig, DriveController


class ClosedLoopBridge(Node):
    def __init__(self):
        super().__init__('closed_loop_bridge')

        # --- Parameters ---
        self.declare_parameter('serial_port', '/dev/ttyTHS1')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('timeout_ms', 500)
        self.declare_parameter('send_rate_hz', 20.0)
        self.declare_parameter('wheel_radius', 0.23)
        self.declare_parameter('wheel_base', 1.0)
        self.declare_parameter('ticks_per_rev', 2400)
        # Broadcast the odom -> base_link TF from wheel odometry. Set FALSE when
        # a downstream fuser (robot_localization EKF) owns that transform, e.g.
        # trov's ekf_odometry / ekf_pointlio_odometry options -- otherwise two
        # nodes fight over odom -> base_link. /wheel/odom is still published.
        self.declare_parameter('publish_tf', True)
        # Real-vehicle drive on 2026-11-06: wheel yaw ran opposite to the gyro. False
        # restores the old sign. Affects /wheel/odom yaw only, not speed or control.
        self.declare_parameter('invert_wheel_yaw', True)
        # closed_loop: speed + yaw-rate control through DriveController.
        # open_loop  : the old direct scaling, kept for motor tests and fallback.
        self.declare_parameter('control_mode', 'closed_loop')
        # raw: encoders + IMU gyro. ekf: /odometry/filtered twist, falling back
        # to raw. Only use ekf with odom_source ekf or ekf_pointlio; the fastlio
        # and pointlio sources publish that topic with an empty twist.
        self.declare_parameter('feedback_source', 'raw')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('ekf_topic', '/odometry/filtered')
        self.declare_parameter('gyro_sign', 1.0)
        self.declare_parameter('odm_timeout_s', 0.3)
        self.declare_parameter('imu_timeout_s', 0.2)
        self.declare_parameter('ekf_timeout_s', 0.2)
        self.declare_parameter('sts_timeout_s', 1.0)
        self.declare_parameter('speed_filter', 0.5)
        self.declare_parameter('gyro_filter', 0.3)
        # Every DriveConfig field is a ROS parameter of the same name.
        for field in fields(DriveConfig):
            self.declare_parameter(field.name, field.default)

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value
        self.timeout_s = self.get_parameter('timeout_ms').value / 1000.0
        send_rate = self.get_parameter('send_rate_hz').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_base = self.get_parameter('wheel_base').value
        self.ticks_per_rev = self.get_parameter('ticks_per_rev').value
        self.publish_tf = self.get_parameter('publish_tf').value
        self.invert_wheel_yaw = self.get_parameter('invert_wheel_yaw').value

        self.meters_per_tick = (2.0 * math.pi * self.wheel_radius) / self.ticks_per_rev

        config = DriveConfig(**{
            f.name: self.get_parameter(f.name).value for f in fields(DriveConfig)})
        self.max_speed = config.max_speed
        self.max_yaw_rate = config.max_yaw_rate
        self.controller = DriveController(config)
        self.closed_loop = self.get_parameter('control_mode').value == 'closed_loop'
        self.feedback_source = self.get_parameter('feedback_source').value
        self.gyro_sign = self.get_parameter('gyro_sign').value
        self.odm_timeout = self.get_parameter('odm_timeout_s').value
        self.imu_timeout = self.get_parameter('imu_timeout_s').value
        self.ekf_timeout = self.get_parameter('ekf_timeout_s').value
        self.sts_timeout = self.get_parameter('sts_timeout_s').value
        self.speed_alpha = self.get_parameter('speed_filter').value
        self.gyro_alpha = self.get_parameter('gyro_filter').value

        # --- Serial ---
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.get_logger().info(f'Serial opened: {port} @ {baud}')
        self.get_logger().info(f'max_speed={self.max_speed} m/s, max_yaw_rate={self.max_yaw_rate} rad/s')
        self.get_logger().info(f'wheel_radius={self.wheel_radius} m, wheel_base={self.wheel_base} m, ticks/rev={self.ticks_per_rev}')
        self.get_logger().info(
            f'control_mode={self.get_parameter("control_mode").value}, '
            f'feedback_source={self.feedback_source}')

        # --- CMD_VEL (ROS2 -> ESP32) ---
        self.throttle = 0.0
        self.yaw = 0.0
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd_time = time.time()
        self.odom_guard_ok = True   # stays true if odom_guard is not running

        # --- Feedback for the control loop ---
        self.wheel_v = 0.0
        self.wheel_time = None
        self.prev_odm_ms = None
        self.prev_odm_host = None
        self.gyro_w = 0.0
        self.gyro_time = None
        self.ekf_v = 0.0
        self.ekf_w = 0.0
        self.ekf_time = None
        self.sts_ok = False
        self.sts_time = None
        self.last_tick = time.monotonic()
        self.last_state = ''

        self.create_subscription(Imu, self.get_parameter('imu_topic').value,
                                 self.imu_callback, qos_profile_sensor_data)
        if self.feedback_source == 'ekf':
            self.create_subscription(Odometry, self.get_parameter('ekf_topic').value,
                                     self.ekf_callback, 10)
        self.drive_status_pub = self.create_publisher(String, '/drive/status', 10)
        self.drive_debug_pub = self.create_publisher(Float32MultiArray, '/drive/debug', 10)

        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.create_subscription(Bool, '/odom_guard/healthy', self.odom_guard_callback, 10)
        self.create_timer(1.0 / send_rate, self.send_packet)

        # --- Odometry (ESP32 -> ROS2) ---
        self.odom_pub = self.create_publisher(Odometry, '/wheel/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_left_ticks = None
        self.prev_right_ticks = None

        # --- Status (ESP32 -> ROS2) ---
        self.status_pub = self.create_publisher(String, '/rover_status', 10)

        # --- Serial read thread ---
        self.running = True
        self.read_thread = threading.Thread(target=self.serial_read_loop, daemon=True)
        self.read_thread.start()

        self.get_logger().info('Bridge running — /cmd_vel -> $CMD, $ODM -> /wheel/odom, $STS -> /rover_status')

    def cmd_vel_callback(self, msg):
        self.cmd_v = msg.linear.x
        self.cmd_w = msg.angular.z

        if self.max_speed > 0.0:
            self.throttle = max(-1.0, min(1.0, msg.linear.x / self.max_speed))
        else:
            self.throttle = 0.0

        if self.max_yaw_rate > 0.0:
            # Positive angular.z turns left; positive firmware yaw turns right.
            turn = 1.0 if self.controller.cfg.invert_turn else -1.0
            self.yaw = max(-1.0, min(1.0, turn * msg.angular.z / self.max_yaw_rate))
        else:
            self.yaw = 0.0

        self.last_cmd_time = time.time()

    def imu_callback(self, msg):
        w = self.gyro_sign * msg.angular_velocity.z
        self.gyro_w += self.gyro_alpha * (w - self.gyro_w)
        self.gyro_time = time.monotonic()

    def ekf_callback(self, msg):
        self.ekf_v = msg.twist.twist.linear.x
        self.ekf_w = msg.twist.twist.angular.z
        self.ekf_time = time.monotonic()

    def update_wheel_speed(self, dl, dr, stamp_ms):
        """Forward speed for the control loop, from the real $ODM time gap.

        Separate from /wheel/odom, which is left unchanged. A repeated firmware
        timestamp means no new reading, so it does not count as fresh data.
        """
        host = time.monotonic()
        if stamp_ms != 0 and self.prev_odm_ms is not None:
            gap = ((stamp_ms - self.prev_odm_ms) & 0xFFFFFFFF) / 1000.0
        elif self.prev_odm_host is not None:
            gap = host - self.prev_odm_host
        else:
            gap = 0.0
        self.prev_odm_ms = stamp_ms
        self.prev_odm_host = host
        if gap <= 0.0:
            return
        speed = ((dl + dr) / 2.0) / gap
        self.wheel_v += self.speed_alpha * (speed - self.wheel_v)
        self.wheel_time = host

    def is_fresh(self, stamp, timeout, now):
        return stamp is not None and (now - stamp) <= timeout

    def feedback(self, now):
        """Return (speed, yaw rate, sensors_ok, source name)."""
        raw_ok = (self.is_fresh(self.wheel_time, self.odm_timeout, now)
                  and self.is_fresh(self.gyro_time, self.imu_timeout, now))
        if self.feedback_source == 'ekf':
            # An exactly zero twist while the wheels turn means this odometry
            # source does not fill in the twist, so it must not be trusted.
            empty = (self.ekf_v == 0.0 and self.ekf_w == 0.0
                     and abs(self.wheel_v) > 0.1)
            if self.is_fresh(self.ekf_time, self.ekf_timeout, now) and not empty:
                return self.ekf_v, self.ekf_w, True, 'ekf'
            self.get_logger().warn('EKF feedback unusable, using encoders + gyro',
                                   throttle_duration_sec=2.0)
        return self.wheel_v, self.gyro_w, raw_ok, 'raw'

    def odom_guard_callback(self, msg):
        if self.odom_guard_ok and not msg.data:
            self.get_logger().error('odom_guard unhealthy: ignoring /cmd_vel')
        elif msg.data and not self.odom_guard_ok:
            self.get_logger().info('odom_guard healthy: /cmd_vel restored')
        self.odom_guard_ok = msg.data

    def send_packet(self):
        if (time.time() - self.last_cmd_time) > self.timeout_s or not self.odom_guard_ok:
            self.throttle = 0.0
            self.yaw = 0.0
            self.cmd_v = 0.0
            self.cmd_w = 0.0

        if self.closed_loop:
            throttle, yaw = self.closed_loop_step()
        else:
            throttle, yaw = self.throttle, self.yaw

        packet = f'$CMD,{throttle:.3f},{yaw:.3f}\n'
        self.ser.write(packet.encode())

    def closed_loop_step(self):
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.2)
        self.last_tick = now

        speed, yaw_rate, sensors_ok, source = self.feedback(now)
        enabled = self.sts_ok and self.is_fresh(self.sts_time, self.sts_timeout, now)
        out = self.controller.update(dt, self.cmd_v, self.cmd_w, speed, yaw_rate,
                                     enabled=enabled, sensors_ok=sensors_ok)

        ctrl = self.controller
        state = f'mode={ctrl.mode} fault={ctrl.fault or "none"} feedback={source}'
        if state != self.last_state:
            self.last_state = state
            if ctrl.fault:
                self.get_logger().error(f'Drive fault: {ctrl.fault}')
            else:
                self.get_logger().info(state)
        status = String()
        status.data = f'{state} breakaway={ctrl.learned_breakaway:.3f}'
        self.drive_status_pub.publish(status)

        # Layout: v_ref, v_meas, w_ref, w_meas, left, right, throttle, yaw
        debug = Float32MultiArray()
        debug.data = [float(x) for x in (ctrl.v_ref, speed, ctrl.w_ref, yaw_rate,
                                         out.left, out.right, out.throttle, out.yaw)]
        self.drive_debug_pub.publish(debug)
        return out.throttle, out.yaw

    def serial_read_loop(self):
        buf = ''
        while self.running:
            try:
                raw = self.ser.read(256)
                if not raw:
                    continue
                buf += raw.decode('utf-8', errors='replace')
                while '\n' in buf:
                    line, buf = buf.split('\n', 1)
                    line = line.strip()
                    if line.startswith('$ODM,'):
                        self.parse_odm(line)
                    elif line.startswith('$STS,'):
                        self.parse_sts(line)
            except Exception as e:
                self.get_logger().warn(f'Serial read error: {e}')
                time.sleep(0.1)

    def parse_odm(self, line):
        try:
            parts = line.split(',')
            if len(parts) != 4:
                return
            left_ticks = int(parts[1])
            right_ticks = int(parts[2])

            if self.prev_left_ticks is None:
                self.prev_left_ticks = left_ticks
                self.prev_right_ticks = right_ticks
                return

            dl = (left_ticks - self.prev_left_ticks) * self.meters_per_tick
            dr = (right_ticks - self.prev_right_ticks) * self.meters_per_tick
            self.prev_left_ticks = left_ticks
            self.prev_right_ticks = right_ticks
            self.update_wheel_speed(dl, dr, int(parts[3]))

            ds = (dl + dr) / 2.0
            dtheta = (dr - dl) / self.wheel_base
            if self.invert_wheel_yaw:
                dtheta = -dtheta

            self.x += ds * math.cos(self.theta + dtheta / 2.0)
            self.y += ds * math.sin(self.theta + dtheta / 2.0)
            self.theta += dtheta

            now = self.get_clock().now().to_msg()

            odom = Odometry()
            odom.header.stamp = now
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
            odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)
            odom.twist.twist.linear.x = ds * 20.0
            odom.twist.twist.angular.z = dtheta * 20.0
            self.odom_pub.publish(odom)

            if self.publish_tf:
                tf = TransformStamped()
                tf.header.stamp = now
                tf.header.frame_id = 'odom'
                tf.child_frame_id = 'base_link'
                tf.transform.translation.x = self.x
                tf.transform.translation.y = self.y
                tf.transform.rotation.z = math.sin(self.theta / 2.0)
                tf.transform.rotation.w = math.cos(self.theta / 2.0)
                self.tf_broadcaster.sendTransform(tf)

        except (ValueError, IndexError):
            pass

    def parse_sts(self, line):
        try:
            parts = line.split(',')
            if len(parts) != 6:
                return
            mode = 'AUTO' if parts[1] == '1' else 'MANUAL'
            armed = 'ARMED' if parts[2] == '1' else 'DISARMED'
            rc_link = 'UP' if parts[3] == '1' else 'DOWN'
            led = 'ON' if parts[4] == '1' else 'OFF'
            deadman = 'PRESSED' if parts[5] == '1' else 'RELEASED'

            self.sts_ok = mode == 'AUTO' and armed == 'ARMED' and rc_link == 'UP'
            self.sts_time = time.monotonic()

            msg = String()
            msg.data = f'mode={mode} armed={armed} rc={rc_link} led={led} deadman={deadman}'
            self.status_pub.publish(msg)
        except (ValueError, IndexError):
            pass

    def destroy_node(self):
        self.running = False
        self.ser.write(b'$CMD,0.000,0.000\n')
        self.ser.close()
        self.get_logger().info('Serial closed, stop packet sent')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ClosedLoopBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
