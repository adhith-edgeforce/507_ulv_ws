"""Control logic for the 507 ULV, used by closed_loop_bridge.py. Required at runtime.

It contains no ROS code, which also lets test/ run it on a laptop.

The vehicle is skid-steer with voltage-only motor drivers, relay reversing and
mechanical gearbox brakes. The firmware has no speed control, so this module
turns a velocity request (v, w) into the $CMD throttle/yaw pair.

Modes
  STOPPED   Brakes on (throttle = yaw = 0).
  PREPARE   Tiny effort in the next direction: opens the brake and sets the
            direction relays while almost no current flows.
  ARC       Both sides turn the same way. Small corrections and gentle curves.
  SPIN      Sides turn opposite ways. In-place rotation, sent when Nav2 asks
            for v = 0.
  STOPPING  Tiny effort so the brake stays open while the vehicle coasts down.
  FAULT     Brakes on until cleared.
  DISABLED  Not armed in AUTO. All controller memory is cleared.

Rules that protect the hardware
  * ARC never reverses a side, and SPIN is only entered from rest, so direction
    relays only switch at near-zero speed.
  * Throttle and yaw are never both sent as 0 while moving, because the firmware
    would slam the brake on.
  * ARC never sends yaw with throttle 0, and SPIN always sends throttle exactly
    0. This avoids the firmware mixer's jump at zero throttle.

Load handling
  Heavy loads mostly raise the force needed to turn. SPIN ramps effort until the
  gyro shows rotation, remembers that level, and starts from it next time.
"""

from dataclasses import dataclass

# Must match OUTER_BOOST in main_rover_pocket.cpp.
OUTER_BOOST = 0.37


@dataclass
class DriveConfig:
    # Limits
    max_speed: float = 0.7           # m/s
    max_yaw_rate: float = 0.8        # rad/s, in-place spin
    max_arc_yaw_rate: float = 0.6    # rad/s, while driving
    accel_limit: float = 0.4         # m/s^2
    yaw_accel_limit: float = 1.0     # rad/s^2
    max_effort_arc: float = 0.7      # 0..1 of full DAC output
    max_effort_spin: float = 0.8
    # Requests below these count as zero
    speed_deadzone: float = 0.03     # m/s
    yaw_deadzone: float = 0.05       # rad/s
    # Feedforward and motor start-up. MEASURE THESE ON THE VEHICLE.
    speed_ff: float = 0.6            # effort per m/s
    yaw_ff: float = 0.35             # differential effort per rad/s
    # Left/right motor balance, ARC forward only. Above 1.0 the left side gets
    # proportionally more effort. 2026-11-07 delivery runs: straight driving needed
    # about 16% more effort on the left, so right curves ran out of inner-side
    # effort and stick-slipped. SPIN and reverse are not affected (not measured).
    arc_left_scale: float = 1.0
    deadband: float = 0.10           # effort at which a side starts to move
    # Feedback gains
    kp_speed: float = 0.4
    ki_speed: float = 0.4
    kp_yaw: float = 0.3
    ki_yaw: float = 0.5
    # Brake and relay timing
    hold_effort: float = 0.02        # opens the brake, too small to drive
    prepare_s: float = 0.4           # brake opening time
    stop_speed: float = 0.05         # m/s, counts as stopped
    stop_yaw_rate: float = 0.08      # rad/s, counts as stopped
    stop_timeout_s: float = 4.0      # brake anyway after this long
    # Spin
    spin_min_rate: float = 0.2       # rad/s, slower than this gets jerky
    spin_breakaway_init: float = 0.25
    spin_ramp_rate: float = 0.25     # effort per second
    breakaway_rate: float = 0.08     # rad/s, gyro confirms rotation
    spin_run_ratio: float = 0.8      # running effort / breakaway effort
    # Fault detection
    stall_s: float = 3.0
    wrong_way_s: float = 0.7
    fault_clear_s: float = 1.0
    # Set true if the wheels-off test shows the vehicle turns backwards
    invert_turn: bool = False


@dataclass
class DriveOutput:
    throttle: float = 0.0
    yaw: float = 0.0
    left: float = 0.0
    right: float = 0.0


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def firmware_mix(throttle, yaw):
    """Python copy of the MIXER_MODE 0 block in computeOutputs()."""
    fwd = 1.0 if throttle >= 0.0 else -1.0
    if throttle == 0.0 and yaw != 0.0:
        left, right = yaw, -yaw
    elif yaw >= 0.0:
        left = throttle + OUTER_BOOST * yaw * fwd
        right = throttle - yaw * fwd
    else:
        left = throttle + yaw * fwd
        right = throttle - OUTER_BOOST * yaw * fwd
    return clamp(left, -1.0, 1.0), clamp(right, -1.0, 1.0)


def inverse_mixer(left, right):
    """Throttle/yaw that makes the firmware output left/right.

    Both sides must have the same direction; opposite directions are SPIN.
    """
    if left * right < 0.0:
        raise ValueError('inverse_mixer needs both sides in the same direction')
    direction = -1.0 if (left < 0.0 or right < 0.0) else 1.0
    a, b = abs(left), abs(right)
    yaw = (a - b) / (1.0 + OUTER_BOOST)
    magnitude = a - OUTER_BOOST * yaw if a >= b else b + OUTER_BOOST * yaw
    return direction * magnitude, yaw


class DriveController:
    def __init__(self, config=None):
        self.cfg = config or DriveConfig()
        self.mode = 'DISABLED'
        self.fault = ''
        self.learned_breakaway = self.cfg.spin_breakaway_init
        self._latched = False
        self._timer = 0.0
        self._clear_timer = 0.0
        self._next = ('idle', 0.0)
        self._active = ('idle', 0.0)
        self._stall_t = 0.0
        self._wrong_t = 0.0
        self._last = DriveOutput()
        self._reset_loops()

    def _reset_loops(self):
        self.v_ref = 0.0
        self.w_ref = 0.0
        self._i_speed = 0.0
        self._i_yaw = 0.0
        self._spin_effort = 0.0
        self._breaking_away = False
        self._stall_t = 0.0
        self._wrong_t = 0.0

    def _enter(self, mode):
        self.mode = mode
        self._timer = 0.0

    def _trip(self, reason, latched):
        self.fault = reason
        self._latched = latched
        self._clear_timer = 0.0
        self._reset_loops()
        self._enter('FAULT')

    def _target(self, v_cmd, w_cmd):
        c = self.cfg
        v = 0.0 if abs(v_cmd) < c.speed_deadzone else clamp(v_cmd, -c.max_speed, c.max_speed)
        w = 0.0 if abs(w_cmd) < c.yaw_deadzone else clamp(w_cmd, -c.max_yaw_rate, c.max_yaw_rate)
        if v != 0.0:
            return ('arc', 1.0 if v > 0.0 else -1.0), v, w
        if w != 0.0:
            return ('spin', 1.0 if w > 0.0 else -1.0), v, w
        return ('idle', 0.0), v, w

    def update(self, dt, v_cmd, w_cmd, v_meas, w_meas, enabled=True, sensors_ok=True):
        """Run one control step and return the DriveOutput to send."""
        target, v, w = self._target(v_cmd, w_cmd)

        if not enabled:
            self._reset_loops()
            self.fault = ''
            self._latched = False
            self._enter('DISABLED')
            return self._emit(DriveOutput())
        if self.mode == 'DISABLED':
            self._enter('STOPPED')

        self._timer += dt
        if self.mode != 'FAULT' and not sensors_ok:
            if self.mode != 'STOPPED' or target[0] != 'idle':
                self._trip('SENSOR_STALE', latched=False)

        handler = {
            'STOPPED': self._stopped, 'PREPARE': self._prepare, 'ARC': self._arc,
            'SPIN': self._spin, 'STOPPING': self._stopping, 'FAULT': self._faulted,
        }[self.mode]
        return self._emit(handler(dt, target, v, w, v_meas, w_meas, sensors_ok))

    def _emit(self, out):
        self._last = out
        return out

    # ---- mode handlers ------------------------------------------------------

    def _stopped(self, dt, target, v, w, v_meas, w_meas, sensors_ok):
        if target[0] == 'idle':
            return DriveOutput()
        self._next = target
        self._enter('PREPARE')
        return self._hold(target)

    def _prepare(self, dt, target, v, w, v_meas, w_meas, sensors_ok):
        if target[0] == 'idle':
            self._enter('STOPPED')
            return DriveOutput()
        if target != self._next:
            self._next = target
            self._timer = 0.0
        if self._timer < self.cfg.prepare_s:
            return self._hold(target)
        self._start_motion(target, v_meas, w_meas)
        return self._hold(target)

    def _start_motion(self, target, v_meas, w_meas):
        self._reset_loops()
        self._active = target
        if target[0] == 'arc':
            self.v_ref = max(0.0, target[1] * v_meas)
            self.w_ref = w_meas
            self._enter('ARC')
        else:
            self._spin_effort = max(self.cfg.hold_effort, 0.85 * self.learned_breakaway)
            self._breaking_away = True
            self._enter('SPIN')

    def _stopping(self, dt, target, v, w, v_meas, w_meas, sensors_ok):
        c = self.cfg
        at_rest = abs(v_meas) < c.stop_speed and abs(w_meas) < c.stop_yaw_rate
        if target == self._active and not at_rest:
            self._start_motion(target, v_meas, w_meas)
            return self._hold(self._active)
        if at_rest:
            if target[0] == 'idle':
                self._enter('STOPPED')
                return DriveOutput()
            self._next = target
            self._enter('PREPARE')
            return self._hold(target)
        if self._timer >= c.stop_timeout_s:
            self._enter('STOPPED')
            return DriveOutput()
        return self._hold(self._active)

    def _faulted(self, dt, target, v, w, v_meas, w_meas, sensors_ok):
        if not self._latched and sensors_ok and target[0] == 'idle':
            self._clear_timer += dt
            if self._clear_timer >= self.cfg.fault_clear_s:
                self.fault = ''
                self._enter('STOPPED')
        else:
            self._clear_timer = 0.0
        return DriveOutput()

    def _arc(self, dt, target, v, w, v_meas, w_meas, sensors_ok):
        c = self.cfg
        if target != self._active:
            self._enter('STOPPING')
            return self._hold(self._active)

        sign = self._active[1]
        speed = sign * v_meas
        step = c.accel_limit * dt
        self.v_ref += clamp(abs(v) - self.v_ref, -step, step)
        w_goal = clamp(w, -c.max_arc_yaw_rate, c.max_arc_yaw_rate)
        step = c.yaw_accel_limit * dt
        self.w_ref += clamp(w_goal - self.w_ref, -step, step)

        err_v = self.v_ref - speed
        err_w = self.w_ref - w_meas
        base = c.speed_ff * self.v_ref + c.kp_speed * err_v + self._i_speed
        base = clamp(base, 0.0, c.max_effort_arc)
        diff = c.yaw_ff * self.w_ref + c.kp_yaw * err_w + self._i_yaw
        # Turn effort cannot exceed the forward effort. The inner side then stops
        # at zero instead of reversing, and steering can never add speed: a
        # heavy load that needs more turn than this needs SPIN, not a faster arc.
        turn_limited = abs(diff) > base
        diff = clamp(diff, -base, base)
        a, b = base - sign * diff, base + sign * diff
        if sign > 0.0:
            a *= c.arc_left_scale
        high = max(a, b)
        saturated = high > c.max_effort_arc
        if saturated:
            over = high - c.max_effort_arc
            a, b = max(0.0, a - over), max(0.0, b - over)

        # Stop the integrators growing while the output cannot respond.
        # There is no active braking, so overshoot can only coast off: hold the
        # speed integrator during the ramp and unwind it fast when over speed.
        ramping = self.v_ref < abs(v) - 1e-6
        if err_v < 0.0:
            self._i_speed = max(-c.max_effort_arc,
                                self._i_speed + 3.0 * c.ki_speed * err_v * dt)
        elif not saturated and not ramping:
            self._i_speed = min(c.max_effort_arc,
                                self._i_speed + c.ki_speed * err_v * dt)
        if not ((saturated or turn_limited) and err_w * diff >= 0.0):
            self._i_yaw = clamp(self._i_yaw + c.ki_yaw * err_w * dt,
                                -c.max_effort_arc, c.max_effort_arc)

        stalled = self.v_ref > 0.1 and speed < 0.03 and saturated
        wrong_speed = self.v_ref > 0.1 and speed < -0.1
        wrong_turn = (abs(self.w_ref) > 0.15 and abs(w_meas) > 0.15
                      and self.w_ref * w_meas < 0.0)
        if self._check_faults(dt, stalled, wrong_speed, wrong_turn, 'ARC_STALL'):
            return DriveOutput()

        left, right = sign * self._drive(a), sign * self._drive(b)
        return self._send(left, right)

    def _spin(self, dt, target, v, w, v_meas, w_meas, sensors_ok):
        c = self.cfg
        if target != self._active:
            self._enter('STOPPING')
            return self._hold(self._active)

        sign = self._active[1]
        rate = sign * w_meas
        goal = clamp(max(abs(w), c.spin_min_rate), 0.0, c.max_yaw_rate)

        if self._breaking_away:
            self.w_ref = 0.0
            if rate >= c.breakaway_rate:
                self.learned_breakaway = (0.5 * self.learned_breakaway
                                          + 0.5 * self._spin_effort)
                self._i_yaw = c.spin_run_ratio * self._spin_effort
                self.w_ref = rate
                self._breaking_away = False
            else:
                self._spin_effort += c.spin_ramp_rate * dt
        if not self._breaking_away:
            step = c.yaw_accel_limit * dt
            self.w_ref += clamp(goal - self.w_ref, -step, step)
            err = self.w_ref - rate
            effort = self._i_yaw + c.kp_yaw * err
            if not ((effort >= c.max_effort_spin and err > 0.0)
                    or (effort <= c.hold_effort and err < 0.0)):
                self._i_yaw += c.ki_yaw * err * dt
            self._spin_effort = effort
        self._spin_effort = clamp(self._spin_effort, c.hold_effort, c.max_effort_spin)

        stalled = self._spin_effort >= c.max_effort_spin and rate < c.breakaway_rate
        wrong_turn = rate < -0.1
        if self._check_faults(dt, stalled, False, wrong_turn, 'SPIN_STALL'):
            return DriveOutput()
        return self._send(-sign * self._spin_effort, sign * self._spin_effort)

    # ---- helpers ------------------------------------------------------------

    def _check_faults(self, dt, stalled, wrong_speed, wrong_turn, stall_name):
        c = self.cfg
        self._stall_t = self._stall_t + dt if stalled else 0.0
        self._wrong_t = self._wrong_t + dt if (wrong_speed or wrong_turn) else 0.0
        if self._stall_t >= c.stall_s:
            self._trip(stall_name, latched=True)
            return True
        if self._wrong_t >= c.wrong_way_s:
            name = 'WRONG_TURN_SIGN' if wrong_turn else 'WRONG_SPEED_SIGN'
            self._trip(name, latched=True)
            return True
        return False

    def _drive(self, effort):
        """Add the motor deadband; below it just keep the brake open."""
        c = self.cfg
        if effort <= 0.001:
            return c.hold_effort
        return min(1.0, c.deadband + (1.0 - c.deadband) * effort)

    def _hold(self, target):
        """Tiny effort in the target direction: brake open, no real drive."""
        e = self.cfg.hold_effort
        if target[0] == 'spin':
            return self._send(-target[1] * e, target[1] * e)
        sign = target[1] if target[1] != 0.0 else 1.0
        return self._send(sign * e, sign * e)

    def _send(self, left, right):
        """Convert side efforts into the $CMD pair."""
        fw_left, fw_right = (right, left) if self.cfg.invert_turn else (left, right)
        if fw_left * fw_right < 0.0:
            throttle, yaw = 0.0, fw_left      # firmware spin path
        else:
            throttle, yaw = inverse_mixer(fw_left, fw_right)
        return DriveOutput(round(throttle, 3), round(yaw, 3), left, right)
