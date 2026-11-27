#!/usr/bin/env python3
"""
drive_logger.py  --  CSV logger for 507 ULV bridge tuning.

Start this ONCE and leave it running for the whole tuning session. Fire as many
drive_pulse.py pulses as you like; they all land in one CSV, segmented later by
analyze_pulse.py using the logged /cmd_vel. Ctrl-C to stop and flush.

Logs one row per /drive/debug message (the bridge publishes it at ~20 Hz while
the closed-loop controller is driving), joining the latest value of each topic:

    /cmd_vel        commanded v, w            (what we asked for)
    /drive/debug    v_ref,v_meas,w_ref,w_meas,left,right,throttle,yaw
    /drive/status   controller mode + learned breakaway
    /wheel/odom     x, y, yaw                 (for spin-drift measurement)

CSV columns:
    t_rel, cmd_v, cmd_w, v_ref, v_meas, w_ref, w_meas,
    left, right, throttle, yaw, odom_x, odom_y, odom_yaw, ctrl_mode, breakaway

Usage (ROS 2 sourced, on the NX):
    python3 drive_logger.py [--out /path/to/file.csv]

Default output:
    ~/ulv_ws/bags/bridge_tune_<YYYYmmdd_HHMMSS>.csv   (falls back to CWD)

Stdlib + rclpy only -- no numpy/pandas, so it runs anywhere ROS 2 does.
"""

import argparse
import csv
import math
import os
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray, String


def yaw_from_quat(z: float, w: float) -> float:
    return 2.0 * math.atan2(z, w)


def parse_status(data: str):
    """'mode=ARC fault=none feedback=raw breakaway=0.412' -> ('ARC', 0.412)."""
    mode = ''
    breakaway = float('nan')
    for tok in data.split():
        if tok.startswith('mode='):
            mode = tok[5:]
        elif tok.startswith('breakaway='):
            try:
                breakaway = float(tok[10:])
            except ValueError:
                pass
    return mode, breakaway


class DriveLogger(Node):
    def __init__(self, out_path: str):
        super().__init__('drive_logger')

        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.ctrl_mode = ''
        self.breakaway = float('nan')

        self.t0 = time.monotonic()
        self.rows = 0

        self.f = open(out_path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow([
            't_rel', 'cmd_v', 'cmd_w', 'v_ref', 'v_meas', 'w_ref', 'w_meas',
            'left', 'right', 'throttle', 'yaw',
            'odom_x', 'odom_y', 'odom_yaw', 'ctrl_mode', 'breakaway'])
        self.out_path = out_path

        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)
        self.create_subscription(Odometry, '/wheel/odom', self._odom_cb, 10)
        self.create_subscription(String, '/drive/status', self._status_cb, 10)
        # /drive/debug is the clock: we write a row each time one arrives.
        self.create_subscription(Float32MultiArray, '/drive/debug',
                                 self._debug_cb, 10)

        self.get_logger().info('Logging to %s  (Ctrl-C to stop)' % out_path)

    def _cmd_cb(self, m: Twist):
        self.cmd_v = m.linear.x
        self.cmd_w = m.angular.z

    def _odom_cb(self, m: Odometry):
        self.odom_x = m.pose.pose.position.x
        self.odom_y = m.pose.pose.position.y
        self.odom_yaw = yaw_from_quat(m.pose.pose.orientation.z,
                                      m.pose.pose.orientation.w)

    def _status_cb(self, m: String):
        self.ctrl_mode, self.breakaway = parse_status(m.data)

    def _debug_cb(self, m: Float32MultiArray):
        d = list(m.data)
        if len(d) < 8:
            return
        v_ref, v_meas, w_ref, w_meas, left, right, throttle, yaw = d[:8]
        t = time.monotonic() - self.t0
        self.w.writerow([
            '%.3f' % t,
            '%.3f' % self.cmd_v, '%.3f' % self.cmd_w,
            '%.3f' % v_ref, '%.3f' % v_meas, '%.3f' % w_ref, '%.3f' % w_meas,
            '%.3f' % left, '%.3f' % right, '%.3f' % throttle, '%.3f' % yaw,
            '%.4f' % self.odom_x, '%.4f' % self.odom_y, '%.4f' % self.odom_yaw,
            self.ctrl_mode, '%.3f' % self.breakaway])
        self.rows += 1
        if self.rows % 100 == 0:
            self.f.flush()


def main():
    ap = argparse.ArgumentParser(description='CSV logger for bridge tuning.')
    ap.add_argument('--out', default=None, help='output CSV path')
    args = ap.parse_args()

    if args.out:
        out = os.path.expanduser(args.out)
    else:
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        bags = os.path.expanduser('~/ulv_ws/bags')
        base = bags if os.path.isdir(bags) else os.getcwd()
        out = os.path.join(base, 'bridge_tune_%s.csv' % stamp)

    rclpy.init()
    node = DriveLogger(out)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.f.flush()
        node.f.close()
        print('\nWrote %d rows to %s' % (node.rows, node.out_path))
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
