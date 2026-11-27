#!/usr/bin/env python3
"""
drive_pulse.py  --  single-shot /cmd_vel publisher for 507 ULV bridge tuning.

Publishes ONE constant (v, w) command for a fixed duration, then publishes
zeros and exits. Zeros are also sent on Ctrl-C and on any exit. This is the
"fire one isolated test" tool for Layer-1 characterization (straight / arc /
spin), so each actuation is a single short, known command you can read back
on /drive/debug.

    SAFETY -- READ BEFORE EVERY USE
    * The operator must be ARMED in AUTO with the DEADMAN in hand.
    * DISARM (or drop the deadman) is the real stop. It cuts the motors in
      firmware regardless of what this script publishes or whether the NX is
      alive. This script's zeroing is only a tidy-up, never your safety.
    * Run in OPEN SPACE, no people or obstacles in the test lane.
    * Start with the smallest values. One pulse at a time, gated by the operator.

Usage (ROS 2 sourced, on the NX):
    python3 drive_pulse.py <v> <w> <duration_s> [--topic /cmd_vel]
                                               [--countdown 3] [--rate 20]
                                               [--force]

Examples (the four Layer-1 tests):
    python3 drive_pulse.py 0.3  0.0  4      # straight  (speed_ff, deadband, L/R split)
    python3 drive_pulse.py 0.3  0.3  4      # left arc   (yaw_ff left)
    python3 drive_pulse.py 0.3 -0.3  4      # right arc  (yaw_ff right -- the weak one)
    python3 drive_pulse.py 0.0  0.4  4      # spin left  (breakaway, drift)
    python3 drive_pulse.py 0.0 -0.4  4      # spin right

Convention: linear.x > 0 drives forward; angular.z > 0 turns LEFT (ROS REP-103).

Pair with drive_logger.py (start it first, leave it running for the whole
session) so every pulse lands in one CSV, then analyze_pulse.py.
"""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

# Soft sanity caps. Above these you must pass --force. The bridge has its own
# hard caps (max_speed 0.7, max_yaw_rate 0.8); these are a fat-finger guard for
# the tuning session, deliberately lower.
SOFT_V = 0.5
SOFT_W = 0.8


class DrivePulse(Node):
    def __init__(self, topic: str):
        super().__init__('drive_pulse')
        self.pub = self.create_publisher(Twist, topic, 10)
        self.topic = topic

    def send(self, v: float, w: float):
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = float(w)
        self.pub.publish(m)

    def zero_burst(self, n: int = 15, period: float = 0.02):
        """Send a short burst of zeros so the bridge sees a definite stop."""
        for _ in range(n):
            self.send(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(period)


def main():
    ap = argparse.ArgumentParser(
        description='Single-shot /cmd_vel pulse for bridge tuning (auto-zeros).')
    ap.add_argument('v', type=float, help='forward speed, m/s (+ forward)')
    ap.add_argument('w', type=float, help='yaw rate, rad/s (+ left)')
    ap.add_argument('duration', type=float, help='seconds to hold the command')
    ap.add_argument('--topic', default='/cmd_vel',
                    help='topic the bridge reads (default /cmd_vel). If the '
                         'collision monitor sits in front of the bridge, either '
                         'publish to the bridge input directly or run in clear '
                         'space so the monitor passes the command through.')
    ap.add_argument('--countdown', type=float, default=3.0,
                    help='seconds of "get ready" before the pulse (default 3)')
    ap.add_argument('--rate', type=float, default=20.0,
                    help='publish rate Hz (default 20; must exceed the bridge '
                         'cmd timeout of ~2 Hz so it never auto-zeros mid-pulse)')
    ap.add_argument('--force', action='store_true',
                    help='allow |v|>%.1f or |w|>%.1f' % (SOFT_V, SOFT_W))
    args = ap.parse_args()

    if (abs(args.v) > SOFT_V or abs(args.w) > SOFT_W) and not args.force:
        print('REFUSING: |v|=%.2f |w|=%.2f exceeds soft cap (%.1f / %.1f). '
              'Re-run with --force if you really mean it.'
              % (abs(args.v), abs(args.w), SOFT_V, SOFT_W), file=sys.stderr)
        sys.exit(2)
    if args.duration <= 0 or args.duration > 30:
        print('REFUSING: duration must be in (0, 30] s.', file=sys.stderr)
        sys.exit(2)

    rclpy.init()
    node = DrivePulse(args.topic)

    period = 1.0 / max(1.0, args.rate)
    print('--------------------------------------------------------------')
    print('  drive_pulse  ->  %s' % args.topic)
    print('  v = %+.3f m/s   w = %+.3f rad/s   for %.1f s'
          % (args.v, args.w, args.duration))
    print('  DEADMAN IN HAND. Disarm to stop. Ctrl-C here also zeros.')
    print('--------------------------------------------------------------')

    try:
        # Countdown. Publishing nothing yet -- vehicle stays put.
        for s in range(int(args.countdown), 0, -1):
            print('  starting in %d ...' % s)
            time.sleep(1.0)

        print('  >> PULSE START')
        end = time.monotonic() + args.duration
        while time.monotonic() < end:
            node.send(args.v, args.w)
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(period)
        print('  >> PULSE END -- zeroing')

    except KeyboardInterrupt:
        print('\n  Ctrl-C -- zeroing')
    finally:
        node.zero_burst()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
        print('  done (zeros sent).')


if __name__ == '__main__':
    main()
