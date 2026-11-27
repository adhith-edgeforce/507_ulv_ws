#!/usr/bin/env python3
"""Odometry divergence guard for the 507 ULV.

Compares the pose speed on /odometry/filtered with what the encoders and gyro
say the vehicle is doing. Written after Point-LIO diverged while the vehicle was
parked on 2026-11-06: its rate stayed at 10 Hz and the EKF followed it, so rate
checks and EKF diagnostics saw nothing wrong.

Trips, and stays tripped until /odom_guard/reset is called:
  PARKED_DRIFT   wheels and gyro still, pose moving
  POSE_FASTER    pose moving much faster than the wheels
  POSE_SPEED     pose speed above anything the vehicle can do
  POSE_INVALID   NaN or infinite pose

Clears by itself when the pose returns:
  POSE_STALE     pose stopped arriving

Publishes /odom_guard/healthy (Bool) and /odom_guard/status (String) at 5 Hz.
closed_loop_bridge zeroes autonomous commands while healthy is false. RC manual
driving is not affected.
"""
from collections import deque
from dataclasses import dataclass
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


@dataclass
class GuardConfig:
    window_s: float = 1.0           # pose speed is measured over this window
    hold_s: float = 1.5             # longer than window_s, so one position step cannot trip
    speed_hold_s: float = 0.4       # POSE_SPEED hold: two 5 Hz checks, so one spike cannot trip
    still_speed: float = 0.03       # m/s, wheels count as still below this
    still_yaw_rate: float = 0.05    # rad/s, gyro counts as still below this
    parked_pose_speed: float = 0.25  # m/s, pose speed allowed while parked
    speed_margin: float = 0.8       # m/s, pose may exceed the wheels by this
    max_pose_speed: float = 3.0     # m/s
    pose_timeout_s: float = 1.0
    reference_timeout_s: float = 0.5


class GuardLogic:
    """ROS-free checks, so they can be tested and run over logged data."""

    def __init__(self, config=None):
        self.cfg = config or GuardConfig()
        self.poses = deque()
        self.wheels = deque()
        self.gyros = deque()
        self.tripped = ''
        self.trip_detail = ''
        self.pending = ''
        self.pending_since = None
        self.pose_time = None

    def _trim(self, buffer, now):
        while buffer and now - buffer[0][0] > self.cfg.window_s:
            buffer.popleft()

    def add_wheel(self, t, speed):
        self.wheels.append((t, abs(speed)))
        self._trim(self.wheels, t)

    def add_gyro(self, t, yaw_rate):
        self.gyros.append((t, abs(yaw_rate)))
        self._trim(self.gyros, t)

    def add_pose(self, t, x, y):
        if not (math.isfinite(x) and math.isfinite(y)):
            self._trip('POSE_INVALID', 'pose is not a finite number')
            return
        self.pose_time = t
        self.poses.append((t, x, y))
        self._trim(self.poses, t)

    def reset(self):
        self.tripped = ''
        self.trip_detail = ''
        self.pending = ''
        self.pending_since = None
        self.poses.clear()

    def _trip(self, reason, detail):
        if not self.tripped:
            self.tripped = reason
            self.trip_detail = detail

    def pose_speed(self):
        if len(self.poses) < 2:
            return None
        t0, x0, y0 = self.poses[0]
        t1, x1, y1 = self.poses[-1]
        if t1 - t0 < 0.7 * self.cfg.window_s:
            return None
        return math.hypot(x1 - x0, y1 - y0) / (t1 - t0)

    def _reference(self, now):
        """Return (top wheel speed, mean gyro rate), or None if not fresh."""
        limit = self.cfg.reference_timeout_s
        if not self.wheels or not self.gyros:
            return None
        if now - self.wheels[-1][0] > limit or now - self.gyros[-1][0] > limit:
            return None
        wheel = max(v for _, v in self.wheels)
        gyro = sum(w for _, w in self.gyros) / len(self.gyros)
        return wheel, gyro

    def evaluate(self, now):
        """Return (healthy, status text)."""
        if self.tripped:
            return False, f'TRIPPED {self.tripped}: {self.trip_detail}'
        if self.pose_time is None:
            return True, 'WAITING for pose'
        if now - self.pose_time > self.cfg.pose_timeout_s:
            return False, f'POSE_STALE: no pose for {now - self.pose_time:.1f} s'

        speed = self.pose_speed()
        if speed is None:
            return True, 'WARMING_UP'
        reference = self._reference(now)
        wheel, gyro = reference if reference else (None, None)

        condition = ''
        hold = self.cfg.hold_s
        if speed > self.cfg.max_pose_speed:
            condition = 'POSE_SPEED'
            hold = self.cfg.speed_hold_s
        elif reference is not None:
            if (wheel < self.cfg.still_speed and gyro < self.cfg.still_yaw_rate
                    and speed > self.cfg.parked_pose_speed):
                condition = 'PARKED_DRIFT'
            elif speed > wheel + self.cfg.speed_margin:
                condition = 'POSE_FASTER'

        if condition != self.pending:
            self.pending = condition
            self.pending_since = now
        if condition and now - self.pending_since >= hold:
            self._trip(condition, f'pose {speed:.2f} m/s, wheels {wheel}, gyro {gyro}')
            return False, f'TRIPPED {self.tripped}: {self.trip_detail}'
        if reference is None:
            return True, f'OK pose {speed:.2f} m/s, NO_REFERENCE from wheels or gyro'
        return True, f'OK pose {speed:.2f} m/s, wheels {wheel:.2f} m/s'


class OdomGuard(Node):
    def __init__(self):
        super().__init__('odom_guard')
        defaults = GuardConfig()
        self.declare_parameter('pose_topic', '/odometry/filtered')
        self.declare_parameter('wheel_topic', '/wheel/odom')
        self.declare_parameter('imu_topic', '/imu/data')
        for name, value in vars(defaults).items():
            self.declare_parameter(name, value)
        config = GuardConfig(**{name: self.get_parameter(name).value
                                for name in vars(defaults)})
        self.logic = GuardLogic(config)
        self.last_state = None

        gp = self.get_parameter
        self.create_subscription(Odometry, gp('pose_topic').value, self.on_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, gp('wheel_topic').value, self.on_wheel,
                                 qos_profile_sensor_data)
        self.create_subscription(Imu, gp('imu_topic').value, self.on_imu,
                                 qos_profile_sensor_data)
        self.healthy_pub = self.create_publisher(Bool, '/odom_guard/healthy', 10)
        self.status_pub = self.create_publisher(String, '/odom_guard/status', 10)
        self.create_service(Trigger, '/odom_guard/reset', self.on_reset)
        self.create_timer(0.2, self.tick)
        self.get_logger().info(f'Watching {gp("pose_topic").value}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        p = msg.pose.pose.position
        self.logic.add_pose(self.now(), p.x, p.y)

    def on_wheel(self, msg):
        self.logic.add_wheel(self.now(), msg.twist.twist.linear.x)

    def on_imu(self, msg):
        self.logic.add_gyro(self.now(), msg.angular_velocity.z)

    def on_reset(self, _request, response):
        self.logic.reset()
        self.get_logger().info('Guard reset')
        response.success = True
        response.message = 'odom_guard reset'
        return response

    def tick(self):
        healthy, text = self.logic.evaluate(self.now())
        self.healthy_pub.publish(Bool(data=healthy))
        self.status_pub.publish(String(data=text))
        if healthy != self.last_state:
            self.last_state = healthy
            if healthy:
                self.get_logger().info(text)
            else:
                self.get_logger().error(text)


def main(args=None):
    rclpy.init(args=args)
    node = OdomGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
