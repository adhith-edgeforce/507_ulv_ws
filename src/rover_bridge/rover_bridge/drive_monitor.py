"""507 ULV drive monitor. Watch what the vehicle does while you drive it by RC.

This tool runs on its own: no bridge is needed. It reads the ESP32 serial port
directly and starts the IMU driver if that is not already running. It only reads
and never writes to the port, so it cannot command the motors.

HOW TO USE
  1. Stop any bridge, because two programs cannot share the serial port.
  2. Run it, naming the run:
       ros2 run rover_bridge drive_monitor --ros-args -p label:=empty
     Other settings: serial_port (/dev/ttyTHS1), imu_port (/dev/ttyUSB0)
  3. Stay parked for 5 seconds, then drive by RC. Keys:
       r  reset the trip distance
       m  type the real distance you drove, to check the encoders
       q  finish, print the summary and save it

Reports are saved in ~/507_drive_logs, one file per run.

WHAT THIS CAN MEASURE
  Top speed and turn rate, encoder distance, gyro direction and noise, data rates.

WHAT THIS CANNOT MEASURE YET: EFFORT
  deadband, speed_ff, yaw_ff and spin_breakaway_init need to know how much effort
  is being applied. In MANUAL the ESP32 does not send that to the Jetson. Options:

  A. ESP32 USB debug port. No firmware change. The firmware already prints
     L=1200(0.97V) R=1180(0.95V) about 10 times a second. Connect the USB cable
     to the Jetson and read it here alongside speed. This keeps RC driving and
     is the closest fit for this tool. Check which /dev/ttyUSB port it gets,
     because the IMU also uses one.

  B. New firmware packet ($OUT in 507_firmware_change_notes.txt). No extra cable,
     and effort is available in MANUAL and AUTO. Needs a firmware change.

  C. Jetson sends fixed steps in open_loop, in AUTO. No cable or firmware change,
     available today, but it is not RC driving. Effort is known because the
     Jetson chose it. See step 3 of CLOSED_LOOP_GUIDE.txt.

  D. Read them from closed-loop runs. /drive/debug shows the output and speed
     together. Good for refining speed_ff and yaw_ff once the vehicle is moving
     safely, but it needs starting guesses first.
"""

from datetime import datetime
import math
import os
import select
import subprocess
import sys
import termios
import threading
import time
import tty

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
import serial

MOVING_YAW = 0.15      # rad/s, both sensors must exceed this to compare signs
STILL_TIME = 1.0       # s with no encoder ticks before the vehicle counts as parked
SAFETY_MARGIN = 0.8    # suggested cap as a share of the measured top value


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class DriveMonitor(Node):
    def __init__(self):
        super().__init__('drive_monitor')
        self.declare_parameter('label', 'run')
        self.declare_parameter('serial_port', '/dev/ttyTHS1')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('imu_port', '/dev/ttyUSB0')
        self.declare_parameter('start_imu', True)
        self.declare_parameter('wheel_radius', 0.23)
        self.declare_parameter('wheel_base', 1.0)
        self.declare_parameter('ticks_per_rev', 2400)
        self.declare_parameter('log_dir', '~/507_drive_logs')
        self.declare_parameter('filter', 0.3)
        self.label = self.get_parameter('label').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.ticks_per_rev = self.get_parameter('ticks_per_rev').value
        self.log_dir = os.path.expanduser(self.get_parameter('log_dir').value)
        self.alpha = self.get_parameter('filter').value
        self.wheel_base = self.get_parameter('wheel_base').value
        self.meters_per_tick = 2.0 * math.pi * self.wheel_radius / self.ticks_per_rev
        self.running = True

        self.started = datetime.now()
        self.lock = threading.Lock()
        self.status = 'no status from the ESP32 yet'

        self.prev_ticks = None
        self.speed = 0.0
        self.wheel_yaw = 0.0
        self.odom_time = None
        self.trip = 0.0
        self.distance_checks = []
        self.top_forward = 0.0
        self.top_reverse = 0.0

        self.gyro = 0.0
        self.imu_time = None
        self.top_left = 0.0
        self.top_right = 0.0
        self.wheel_top_left = 0.0
        self.wheel_top_right = 0.0
        self.signs_agree = 0
        self.signs_differ = 0

        self.last_motion = time.monotonic()
        self.still_n = 0
        self.still_sum = 0.0
        self.still_sq = 0.0
        self.still_peak = 0.0

        self.odom_count = 0
        self.imu_count = 0
        self.first_odom = None
        self.first_imu = None
        self.last_odom = None
        self.last_imu = None

        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)

    def read_serial(self, port):
        """Read $ODM and $STS lines. This tool never writes to the port."""
        buf = ''
        while self.running:
            try:
                raw = port.read(256)
            except (OSError, serial.SerialException):
                self.status = 'serial port lost'
                return
            buf += raw.decode('utf-8', errors='replace')
            while '\n' in buf:
                line, buf = buf.split('\n', 1)
                parts = line.strip().split(',')
                try:
                    if parts[0] == '$ODM' and len(parts) == 4:
                        self.on_ticks(int(parts[1]), int(parts[2]), int(parts[3]))
                    elif parts[0] == '$STS' and len(parts) == 6:
                        self.status = (
                            f'{"AUTO" if parts[1] == "1" else "MANUAL"} '
                            f'{"ARMED" if parts[2] == "1" else "DISARMED"} '
                            f'RC {"UP" if parts[3] == "1" else "DOWN"}')
                except ValueError:
                    pass

    def on_ticks(self, left, right, stamp_ms):
        now = time.monotonic()
        with self.lock:
            self.odom_count += 1
            self.first_odom = self.first_odom or now
            self.last_odom = now
            self.odom_time = now
            if self.prev_ticks is not None:
                left0, right0, stamp0, now0 = self.prev_ticks
                if stamp_ms != 0:
                    dt = ((stamp_ms - stamp0) & 0xFFFFFFFF) / 1000.0
                else:
                    dt = now - now0
                dl = (left - left0) * self.meters_per_tick
                dr = (right - right0) * self.meters_per_tick
                moved = (dl + dr) / 2.0
                self.trip += abs(moved)
                if left != left0 or right != right0:
                    self.last_motion = now
                if 0.0 < dt < 0.5:
                    self.speed += self.alpha * (moved / dt - self.speed)
                    yaw_rate = (dr - dl) / self.wheel_base / dt
                    self.wheel_yaw += self.alpha * (yaw_rate - self.wheel_yaw)
                    self.top_forward = max(self.top_forward, self.speed)
                    self.top_reverse = max(self.top_reverse, -self.speed)
                    self.wheel_top_left = max(self.wheel_top_left, self.wheel_yaw)
                    self.wheel_top_right = max(self.wheel_top_right, -self.wheel_yaw)
            self.prev_ticks = (left, right, stamp_ms, now)

    def on_imu(self, msg):
        now = time.monotonic()
        raw = msg.angular_velocity.z
        with self.lock:
            self.imu_count += 1
            self.first_imu = self.first_imu or now
            self.last_imu = now
            self.imu_time = now
            self.gyro += self.alpha * (raw - self.gyro)
            self.top_left = max(self.top_left, self.gyro)
            self.top_right = max(self.top_right, -self.gyro)

            if self.odom_time is None or now - self.odom_time > 0.3:
                return
            if now - self.last_motion > STILL_TIME:
                self.still_n += 1
                self.still_sum += raw
                self.still_sq += raw * raw
                self.still_peak = max(self.still_peak, abs(raw))
            if abs(self.gyro) > MOVING_YAW and abs(self.wheel_yaw) > MOVING_YAW:
                if self.gyro * self.wheel_yaw > 0.0:
                    self.signs_agree += 1
                else:
                    self.signs_differ += 1

    def reset_trip(self):
        with self.lock:
            self.trip = 0.0

    def add_distance_check(self, actual):
        with self.lock:
            self.distance_checks.append((actual, self.trip))

    @staticmethod
    def rate(count, first, last):
        if count < 2 or first is None or last <= first:
            return 0.0
        return (count - 1) / (last - first)

    def live_line(self):
        now = time.monotonic()
        with self.lock:
            odom_ok = self.odom_time is not None and now - self.odom_time < 0.5
            imu_ok = self.imu_time is not None and now - self.imu_time < 0.5
            line = f'{self.status} | speed {self.speed:+.2f} m/s (top +{self.top_forward:.2f}/-{self.top_reverse:.2f})'
            if imu_ok:
                line += (f' turn {self.gyro:+.2f} rad/s '
                         f'(L {self.top_left:.2f} R {self.top_right:.2f})')
            else:
                line += f' turn {self.wheel_yaw:+.2f} rad/s (encoders)'
            line += f' trip {self.trip:.2f} m'
        if not odom_ok:
            line += '  NO ENCODER DATA: check serial_port'
        if not imu_ok:
            line += '  NO IMU'
        return line

    def report(self):
        with self.lock:
            lines = [
                '507 ULV DRIVE MONITOR REPORT',
                f'Run: {self.label}',
                f'Started: {self.started:%d %b %Y %H:%M:%S}',
                f'Last status: {self.status}',
                '',
                'MEASURED',
                f'  Top speed forward : {self.top_forward:.2f} m/s',
                f'  Top speed reverse : {self.top_reverse:.2f} m/s',
                f'  Top turn left     : {self.top_left:.2f} rad/s',
                f'  Top turn right    : {self.top_right:.2f} rad/s',
                f'  Encoder top turn  : left {self.wheel_top_left:.2f}, right '
                f'{self.wheel_top_right:.2f} rad/s (reads high when skidding)',
                f'  Encoder data rate : '
                f'{self.rate(self.odom_count, self.first_odom, self.last_odom):.1f} Hz'
                ' (expected about 20)',
                f'  IMU rate          : '
                f'{self.rate(self.imu_count, self.first_imu, self.last_imu):.1f} Hz',
                '',
                'CHECKS',
            ]
            lines += self.gyro_lines() + self.still_lines() + self.distance_lines()
            lines += ['', 'SUGGESTED FOR config/bridge.yaml']
            lines += self.suggestion_lines()
            lines += [
                '',
                'NOT MEASURED (needs effort data, see the top of drive_monitor.py)',
                '  deadband, speed_ff, yaw_ff, spin_breakaway_init',
                'NOT MEASURED (time it by hand)',
                '  prepare_s',
            ]
        return '\n'.join(lines) + '\n'

    def gyro_lines(self):
        total = self.signs_agree + self.signs_differ
        if total < 10:
            return ['  Gyro direction    : not checked, make a few turns']
        if self.signs_agree >= 0.9 * total:
            return ['  Gyro direction    : matches the encoders, gyro_sign 1.0 looks right.',
                    '                      Confirm a LEFT turn shows a positive turn value.']
        if self.signs_differ >= 0.9 * total:
            return ['  Gyro direction    : OPPOSITE to the encoders. Check that a LEFT turn',
                    '                      shows positive. If not, set gyro_sign: -1.0.',
                    '                      If it does, the encoder sides or signs are wrong.']
        return ['  Gyro direction    : mixed readings, repeat with clear turns']

    def still_lines(self):
        if self.still_n < 50:
            return ['  Gyro when parked  : not checked, stay parked for 5 seconds']
        mean = self.still_sum / self.still_n
        spread = math.sqrt(max(0.0, self.still_sq / self.still_n - mean * mean))
        lines = [f'  Gyro when parked  : offset {mean:+.4f}, noise {spread:.4f}, '
                 f'peak {self.still_peak:.3f} rad/s']
        if self.still_peak >= 0.08:
            lines.append('                      Peak reaches breakaway_rate (0.08). '
                         'Raise that setting.')
        return lines

    def distance_lines(self):
        if not self.distance_checks:
            return ['  Encoder distance  : not checked, press m after a measured drive']
        lines = []
        for actual, reported in self.distance_checks:
            error = 100.0 * (reported - actual) / actual
            lines.append(f'  Encoder distance  : real {actual:.2f} m, reported '
                         f'{reported:.2f} m, error {error:+.1f}%')
        scales = [a / r for a, r in self.distance_checks if r > 0.0]
        if scales:
            scale = sum(scales) / len(scales)
            lines += [
                f'                      If tyre size is the cause: wheel_radius '
                f'{self.wheel_radius * scale:.4f}',
                f'                      If encoder count is the cause: ticks_per_rev '
                f'{self.ticks_per_rev / scale:.0f}',
                '                      A small error is usually tyre size. '
                'A large one is usually ticks.',
            ]
        return lines

    def suggestion_lines(self):
        lines = []
        if self.top_forward >= 0.1:
            lines.append(f'  max_speed: {SAFETY_MARGIN * self.top_forward:.2f}')
        else:
            lines.append('  max_speed: not measured, drive at full stick')
        turn = min(self.top_left, self.top_right)
        if turn >= 0.1:
            lines.append(f'  max_yaw_rate: {SAFETY_MARGIN * turn:.2f}')
        else:
            lines.append('  max_yaw_rate: not measured, needs the IMU and a full-stick '
                         'spin both ways')
        lines += [
            '  These are 80% of what was reached, so the controller has effort left.',
            '  Only valid if you used full stick. Use the heaviest load run, and',
            '  keep the Nav2 speeds at or below them.',
        ]
        return lines

    def save(self, text):
        os.makedirs(self.log_dir, exist_ok=True)
        name = f'drive_{self.started:%Y%m%d_%H%M%S}_{self.label}.txt'
        path = os.path.join(self.log_dir, name)
        with open(path, 'w') as f:
            f.write(text)
        return path


def read_key(timeout):
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if ready else ''


def ask_distance(node, saved):
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
    try:
        answer = input('\nReal distance in metres (Enter to cancel): ').strip()
        if answer:
            actual = float(answer)
            if actual > 0.0:
                node.add_distance_check(actual)
    except ValueError:
        print('Not a number, ignored.')
    finally:
        tty.setcbreak(sys.stdin)


def start_imu_driver(port):
    """Start the hwt605 driver directly. Returns the process, or None."""
    try:
        prefix = get_package_prefix('hwt605_driver_fast')
    except PackageNotFoundError:
        print('IMU driver package not found: continuing without the IMU.')
        return None
    command = [os.path.join(prefix, 'lib', 'hwt605_driver_fast', 'hwt605_node'),
               '--ros-args', '-p', f'port:={port}']
    return subprocess.Popen(command, stdin=subprocess.DEVNULL,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def run(node):
    if node.count_publishers('/wheel/odom') > 0:
        print('A bridge is running. Stop it first: both would read the same serial '
              'port and each would lose data.')
        return None
    port_name = node.get_parameter('serial_port').value
    try:
        port = serial.Serial(port_name, node.get_parameter('baud_rate').value, timeout=0.1)
    except (OSError, serial.SerialException) as error:
        print(f'Cannot open {port_name}: {error}')
        return None

    imu = None
    if node.get_parameter('start_imu').value and node.count_publishers('/imu/data') == 0:
        imu = start_imu_driver(node.get_parameter('imu_port').value)
    reader = threading.Thread(target=node.read_serial, args=(port,), daemon=True)
    reader.start()

    interactive = sys.stdin.isatty()
    saved = termios.tcgetattr(sys.stdin) if interactive else None
    if interactive:
        tty.setcbreak(sys.stdin)
    print('Watching only, no motor commands. Stay parked for 5 s, then drive.')
    print('Keys: r reset trip, m enter real distance, q finish')
    try:
        while rclpy.ok():
            sys.stdout.write('\r\033[K' + node.live_line())
            sys.stdout.flush()
            if not interactive:
                time.sleep(0.2)
                continue
            key = read_key(0.2)
            if key == 'q':
                break
            if key == 'r':
                node.reset_trip()
            if key == 'm':
                ask_distance(node, saved)
    except KeyboardInterrupt:
        pass
    finally:
        if interactive:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        node.running = False
        reader.join(timeout=1.0)
        port.close()
        if imu is not None:
            imu.terminate()
            try:
                imu.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                imu.kill()

    text = node.report()
    print('\n\n' + text)
    return node.save(text)


def main(args=None):
    rclpy.init(args=args)
    node = DriveMonitor()

    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass

    spinner = threading.Thread(target=spin, daemon=True)
    spinner.start()
    time.sleep(1.5)     # let ROS discovery find any bridge or IMU already running

    path = run(node)
    if path:
        print(f'Saved: {path}')
    if rclpy.ok():
        rclpy.shutdown()
    spinner.join(timeout=2.0)
    node.destroy_node()
