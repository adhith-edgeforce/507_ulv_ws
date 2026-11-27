import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import serial
import threading
import time
import math


class CmdVelBridge(Node):
    def __init__(self):
        super().__init__('cmd_vel_bridge')

        # --- Parameters ---
        self.declare_parameter('serial_port', '/dev/ttyTHS1')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('max_speed', 1.0)
        self.declare_parameter('max_yaw_rate', 1.0)
        self.declare_parameter('timeout_ms', 500)
        self.declare_parameter('send_rate_hz', 20.0)
        self.declare_parameter('wheel_radius', 0.23)
        self.declare_parameter('wheel_base', 0.90)
        self.declare_parameter('ticks_per_rev', 2400)
        # Broadcast the odom -> base_link TF from wheel odometry. Set FALSE when
        # a downstream fuser (robot_localization EKF) owns that transform, e.g.
        # trov's ekf_odometry / ekf_pointlio_odometry options -- otherwise two
        # nodes fight over odom -> base_link. /wheel/odom is still published.
        self.declare_parameter('publish_tf', True)

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value
        self.max_speed = self.get_parameter('max_speed').value
        self.max_yaw_rate = self.get_parameter('max_yaw_rate').value
        self.timeout_s = self.get_parameter('timeout_ms').value / 1000.0
        send_rate = self.get_parameter('send_rate_hz').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_base = self.get_parameter('wheel_base').value
        self.ticks_per_rev = self.get_parameter('ticks_per_rev').value
        self.publish_tf = self.get_parameter('publish_tf').value

        self.meters_per_tick = (2.0 * math.pi * self.wheel_radius) / self.ticks_per_rev

        # --- Serial ---
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.get_logger().info(f'Serial opened: {port} @ {baud}')
        self.get_logger().info(f'max_speed={self.max_speed} m/s, max_yaw_rate={self.max_yaw_rate} rad/s')
        self.get_logger().info(f'wheel_radius={self.wheel_radius} m, wheel_base={self.wheel_base} m, ticks/rev={self.ticks_per_rev}')

        # --- CMD_VEL (ROS2 -> ESP32) ---
        self.throttle = 0.0
        self.yaw = 0.0
        self.last_cmd_time = time.time()

        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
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
        if self.max_speed > 0.0:
            self.throttle = max(-1.0, min(1.0, msg.linear.x / self.max_speed))
        else:
            self.throttle = 0.0

        if self.max_yaw_rate > 0.0:
            self.yaw = max(-1.0, min(1.0, msg.angular.z / self.max_yaw_rate))
        else:
            self.yaw = 0.0

        self.last_cmd_time = time.time()

    def send_packet(self):
        if (time.time() - self.last_cmd_time) > self.timeout_s:
            self.throttle = 0.0
            self.yaw = 0.0

        packet = f'$CMD,{self.throttle:.3f},{self.yaw:.3f}\n'
        self.ser.write(packet.encode())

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

            ds = (dl + dr) / 2.0
            dtheta = (dr - dl) / self.wheel_base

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
    node = CmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
