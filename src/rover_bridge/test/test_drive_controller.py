"""Controller tests against a simulated vehicle. The plant is a rough model:
it proves the logic and the safety rules, not the final gains."""
import random

import pytest

from rover_bridge.drive_controller import (
    DriveConfig, DriveController, firmware_mix, inverse_mixer)

DT = 0.05


class Vehicle:
    """Firmware mixer + voltage motors + relays + brake + skid friction."""

    def __init__(self, load=1.0, swapped_gyro=False, wired_backwards=False, left_strength=1.0):
        self.load = load
        self.left_strength = left_strength      # <1.0: left motor weaker than right
        self.wired_backwards = wired_backwards
        self.v = 0.0
        self.w = 0.0
        self.swapped_gyro = swapped_gyro
        self.left = self.right = 0.0
        self.brake = True
        self.moving_relay_flips = 0
        self.moving_brake_hits = 0
        self.delay = [(0.0, 0.0), (0.0, 0.0)]     # about 100 ms of sensor lag

    def step(self, throttle, yaw, dt=DT):
        left, right = firmware_mix(throttle, yaw)
        if self.wired_backwards:
            left, right = right, left
        for new, old in ((left, self.left), (right, self.right)):
            if new * old < 0.0 and (abs(self.v) > 0.1 or abs(self.w) > 0.15):
                self.moving_relay_flips += 1
        brake = left == 0.0 and right == 0.0
        if brake and not self.brake and (abs(self.v) > 0.1 or abs(self.w) > 0.15):
            self.moving_brake_hits += 1
        self.left, self.right, self.brake = left, right, brake

        mass = 1.0 + 0.5 * (self.load - 1.0)
        if brake:
            self.v *= 0.5
            self.w *= 0.5
        else:
            # Volts above the motor's start level, less back-EMF.
            def force(u, speed):
                active = max(0.0, abs(u) - 0.08)
                f = active * 3.0 * (1.0 if u >= 0 else -1.0)
                return f - 1.5 * speed if active > 0 else -0.3 * speed
            fl = force(left, self.v - 0.5 * self.w) * self.left_strength
            fr = force(right, self.v + 0.5 * self.w)
            acc = (fl + fr - 0.05 * self.load * sign(self.v)) / mass
            # Sliding friction points against the contact patch's total motion,
            # so rolling forward leaves less of it to resist turning.
            turn_slip = abs(self.w) * 0.5 + 0.02
            rolling = turn_slip / (turn_slip ** 2 + self.v ** 2) ** 0.5
            scrub = 0.45 * self.load * rolling
            torque = fr - fl
            if abs(self.v) < 0.05 and abs(self.w) < 0.01 and abs(torque) < scrub * 1.4:
                wacc, self.w = 0.0, 0.0        # static scrub holds it
            else:
                wacc = (torque - scrub * sign(self.w or torque)) / (1.5 * mass)
            self.v += acc * dt
            self.w += wacc * dt
            if abs(self.v) < 0.005 and left * right <= 0.0:
                self.v = 0.0
        self.delay.append((self.v, -self.w if self.swapped_gyro else self.w))
        return self.delay.pop(0)


def sign(x):
    return (x > 0) - (x < 0)


def run(ctrl, plant, v, w, seconds, meas=(0.0, 0.0), check=None, **kw):
    for _ in range(int(seconds / DT)):
        out = ctrl.update(DT, v, w, meas[0], meas[1], **kw)
        if check:
            check(out)
        meas = plant.step(out.throttle, out.yaw)
    return meas


def no_mixer_jump(out):
    """Never yaw with zero throttle in ARC, and SPIN throttle is exactly zero."""
    if out.left * out.right < 0.0:
        assert out.throttle == 0.0
    elif out.throttle == 0.0:
        assert out.yaw == 0.0


# ---- mixer ------------------------------------------------------------------

def test_inverse_mixer_round_trip():
    rng = random.Random(1)
    for _ in range(5000):
        a, b = rng.random(), rng.random()
        for s in (1.0, -1.0):
            left, right = firmware_mix(*inverse_mixer(s * a, s * b))
            assert left == pytest.approx(s * a, abs=1e-9)
            assert right == pytest.approx(s * b, abs=1e-9)


def test_rounding_cannot_reach_the_spin_branch():
    rng = random.Random(2)
    for _ in range(20000):
        t, y = inverse_mixer(rng.random() * 0.01, rng.random() * 0.01)
        if round(t, 3) == 0.0:
            assert round(y, 3) == 0.0


def test_positive_yaw_rate_drives_the_right_side_faster():
    c = DriveController()
    plant = Vehicle()
    run(c, plant, 0.0, 0.5, 3.0)
    assert c.mode == 'SPIN'
    assert plant.right > 0.0 > plant.left


# ---- tracking under load, same gains ----------------------------------------

@pytest.mark.parametrize('load', [1.0, 2.0, 3.0])
def test_arc_tracks_speed_and_turn(load):
    c, plant = DriveController(), Vehicle(load)
    top = [0.0]

    def check(out):
        no_mixer_jump(out)
        top[0] = max(top[0], plant.v)
    m = run(c, plant, 0.5, 0.2, 15.0, check=check)
    assert c.mode == 'ARC'
    assert m[0] == pytest.approx(0.5, abs=0.06)
    assert top[0] < 0.65                        # brief overshoot, steering adds none
    assert m[1] == pytest.approx(0.2, abs=0.06)


@pytest.mark.parametrize('load', [1.0, 2.0, 3.0])
def test_spin_reaches_rate_and_learns_load(load):
    c, plant = DriveController(), Vehicle(load)
    m = run(c, plant, 0.0, 0.5, 15.0, check=no_mixer_jump)
    assert c.mode == 'SPIN'
    assert m[1] == pytest.approx(0.5, abs=0.08)
    assert abs(m[0]) < 0.05


def test_heavier_load_learns_higher_breakaway():
    learned = []
    for load in (1.0, 3.0):
        c, plant = DriveController(), Vehicle(load)
        run(c, plant, 0.0, 0.5, 8.0)
        learned.append(c.learned_breakaway)
    assert learned[1] > learned[0]


# ---- hardware protection ----------------------------------------------------

def test_arc_to_spin_and_back_is_gentle():
    c, plant = DriveController(), Vehicle(2.0)
    m = run(c, plant, 0.6, 0.0, 6.0, check=no_mixer_jump)
    m = run(c, plant, 0.0, 0.5, 12.0, m, check=no_mixer_jump)
    assert c.mode == 'SPIN'
    m = run(c, plant, 0.6, 0.1, 12.0, m, check=no_mixer_jump)
    assert c.mode == 'ARC'
    run(c, plant, 0.0, 0.0, 12.0, m, check=no_mixer_jump)
    assert c.mode == 'STOPPED'
    assert plant.moving_relay_flips == 0
    assert plant.moving_brake_hits == 0


def test_spin_direction_change_passes_through_rest():
    c, plant = DriveController(), Vehicle(2.0)
    m = run(c, plant, 0.0, 0.5, 8.0)
    run(c, plant, 0.0, -0.5, 10.0, m)
    assert c.mode == 'SPIN' and plant.right < 0.0 < plant.left
    assert plant.moving_relay_flips == 0


def test_inner_side_never_reverses_in_arc():
    c, plant = DriveController(), Vehicle()

    def check(out):
        assert out.left * out.right >= 0.0
    run(c, plant, 0.2, 0.6, 10.0, check=check)


def test_brake_opens_before_real_effort():
    c = DriveController()
    c.update(DT, 0, 0, 0, 0)
    out = c.update(DT, 0.5, 0.0, 0.0, 0.0)
    assert c.mode == 'PREPARE' and 0.0 < out.throttle <= c.cfg.hold_effort


# ---- safety -----------------------------------------------------------------

def test_disable_clears_memory_and_does_not_lurch():
    c, plant = DriveController(), Vehicle(3.0)
    m = run(c, plant, 0.5, 0.0, 6.0)
    out = c.update(DT, 0.5, 0.0, m[0], m[1], enabled=False)
    assert (out.throttle, out.yaw) == (0.0, 0.0)
    for _ in range(100):
        c.update(DT, 0.5, 0.0, 0.0, 0.0, enabled=False)
    assert c.mode == 'DISABLED' and c.v_ref == 0.0 and c._i_speed == 0.0
    c.update(DT, 0.5, 0.0, 0.0, 0.0)
    out = c.update(DT, 0.5, 0.0, 0.0, 0.0)
    assert abs(out.throttle) <= c.cfg.hold_effort


def test_stale_sensors_stop_then_recover_when_idle():
    c, plant = DriveController(), Vehicle()
    m = run(c, plant, 0.5, 0.0, 4.0)
    out = c.update(DT, 0.5, 0.0, m[0], m[1], sensors_ok=False)
    assert c.fault == 'SENSOR_STALE' and (out.throttle, out.yaw) == (0.0, 0.0)
    for _ in range(int(c.cfg.fault_clear_s / DT) + 2):
        c.update(DT, 0.0, 0.0, 0.0, 0.0)
    assert c.mode == 'STOPPED' and c.fault == ''


def test_no_motion_is_refused_without_sensors():
    c = DriveController()
    c.update(DT, 0.0, 0.0, 0.0, 0.0, sensors_ok=False)
    assert c.mode == 'STOPPED'
    out = c.update(DT, 0.5, 0.0, 0.0, 0.0, sensors_ok=False)
    assert c.mode == 'FAULT' and (out.throttle, out.yaw) == (0.0, 0.0)


def test_spin_stall_faults_and_latches_until_disarmed():
    c = DriveController()
    for _ in range(int(20 / DT)):
        out = c.update(DT, 0.0, 0.5, 0.0, 0.0)     # gyro never moves
    assert c.fault == 'SPIN_STALL' and (out.throttle, out.yaw) == (0.0, 0.0)
    for _ in range(100):
        c.update(DT, 0.0, 0.0, 0.0, 0.0)
    assert c.fault == 'SPIN_STALL'
    c.update(DT, 0.0, 0.0, 0.0, 0.0, enabled=False)
    c.update(DT, 0.0, 0.0, 0.0, 0.0)
    assert c.mode == 'STOPPED' and c.fault == ''


def test_reversed_gyro_is_caught_instead_of_running_away():
    c, plant = DriveController(), Vehicle(swapped_gyro=True)
    run(c, plant, 0.0, 0.5, 15.0)
    assert c.fault in ('WRONG_TURN_SIGN', 'SPIN_STALL')
    assert plant.left == 0.0 and plant.right == 0.0


def test_backwards_wiring_is_caught_then_fixed_by_invert_turn():
    c, plant = DriveController(), Vehicle(wired_backwards=True)
    run(c, plant, 0.0, 0.5, 8.0)
    assert c.fault == 'WRONG_TURN_SIGN'

    c = DriveController(DriveConfig(invert_turn=True))
    plant = Vehicle(wired_backwards=True)
    m = run(c, plant, 0.0, 0.5, 15.0)
    assert c.mode == 'SPIN' and m[1] == pytest.approx(0.5, abs=0.08)


# ---- left/right balance (2026-11-07) -----------------------------------------

def _right_curve(scale, strength=0.86, seconds=15.0):
    c = DriveController(DriveConfig(arc_left_scale=scale))
    plant = Vehicle(left_strength=strength)
    inner_off = [0]

    def check(out):
        no_mixer_jump(out)
        if abs(out.right) < 0.06:
            inner_off[0] += 1
    m = run(c, plant, 0.5, -0.15, seconds, check=check)
    return c, m, inner_off[0] / (seconds / DT)


def test_default_scale_changes_nothing():
    assert DriveConfig().arc_left_scale == 1.0


def test_left_scale_keeps_inner_side_driving_on_right_curves():
    c0, m0, off0 = _right_curve(1.0)
    c1, m1, off1 = _right_curve(1.16)
    assert c1.mode == 'ARC'
    assert m1[0] == pytest.approx(0.5, abs=0.06)
    assert m1[1] == pytest.approx(-0.15, abs=0.05)
    assert off1 <= off0                      # inner side cut off no more often


def test_left_scale_is_not_applied_in_reverse_or_spin():
    for v, w in ((-0.3, 0.0), (0.0, 0.5)):
        outs = []
        for scale in (1.0, 1.5):
            c, plant = DriveController(DriveConfig(arc_left_scale=scale)), Vehicle()
            o = []
            run(c, plant, v, w, 4.0, check=lambda out: o.append((out.left, out.right)))
            outs.append(o)
        assert outs[0] == outs[1]
