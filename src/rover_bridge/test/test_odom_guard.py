"""Checks for GuardLogic using synthetic motion at realistic sensor rates."""
from rover_bridge.odom_guard import GuardConfig, GuardLogic


def run(pose, wheel, gyro, seconds, logic=None, start=0.0):
    """Feed pose(t), wheel(t), gyro(t) at 50, 20 and 100 Hz. Return first trip time."""
    logic = logic or GuardLogic()
    first = None
    for i in range(int(seconds * 100)):
        t = start + i * 0.01
        logic.add_gyro(t, gyro(t))
        if i % 5 == 0:
            logic.add_wheel(t, wheel(t))
        if i % 2 == 0:
            x, y = pose(t)
            logic.add_pose(t, x, y)
        if i % 20 == 0:
            healthy, _ = logic.evaluate(t)
            if not healthy and first is None:
                first = t
    return first, logic


def still(_t):
    return 0.0


def test_parked_is_healthy():
    first, _ = run(lambda t: (0.005 * (int(t * 10) % 2), 0.0), still, still, 30)
    assert first is None


def test_normal_drive_is_healthy():
    first, _ = run(lambda t: (1.2 * t, 0.0), lambda t: 1.2, still, 30)
    assert first is None


def test_spin_in_place_is_healthy():
    first, _ = run(lambda t: (0.0, 0.0), still, lambda t: 0.8, 30)
    assert first is None


def test_wheels_slipping_without_motion_is_healthy():
    first, _ = run(lambda t: (0.0, 0.0), lambda t: 1.0, still, 30)
    assert first is None


def test_measured_failure_rate_while_parked_trips_quickly():
    # 3.6 m/s^2 is the divergence rate measured on 2026-11-06, starting at t = 10 s.
    def pose(t):
        d = max(t - 10.0, 0.0)
        return 0.5 * 3.6 * d * d, 0.0

    first, logic = run(pose, still, still, 30)
    assert first is not None and first < 13.0
    # The pose passes the 3 m/s limit before the parked hold time ends.
    assert logic.tripped in ('PARKED_DRIFT', 'POSE_SPEED')


def test_divergence_while_driving_trips():
    def pose(t):
        d = max(t - 10.0, 0.0)
        return 0.5 * t + 0.5 * 3.6 * d * d, 0.0

    first, logic = run(pose, lambda t: 0.5, still, 30)
    assert first is not None and first < 14.0
    assert logic.tripped in ('POSE_FASTER', 'POSE_SPEED')


def test_trip_latches_until_reset():
    def pose(t):
        return (1.0 * t, 0.0) if t < 5.0 else (5.0, 0.0)

    _, logic = run(pose, still, still, 20)
    assert logic.tripped
    assert logic.evaluate(20.0)[0] is False
    logic.reset()
    first, _ = run(lambda t: (5.0, 0.0), still, still, 5, logic=logic, start=20.0)
    assert first is None


def test_stale_pose_is_unhealthy_then_clears():
    logic = GuardLogic()
    logic.add_pose(0.0, 0.0, 0.0)
    assert logic.evaluate(2.0)[0] is False
    logic.add_pose(2.1, 0.0, 0.0)
    assert logic.evaluate(2.2)[0] is True


def test_invalid_pose_trips():
    logic = GuardLogic()
    logic.add_pose(0.0, float('nan'), 0.0)
    assert logic.evaluate(0.1)[0] is False


def test_impossible_speed_trips_without_wheels_or_gyro():
    logic = GuardLogic(GuardConfig())
    for i in range(100):
        t = i * 0.02
        logic.add_pose(t, i * 0.2, 0.0)
        if i % 10 == 0:
            logic.evaluate(t)
    assert logic.evaluate(2.0)[0] is False
    assert logic.tripped == 'POSE_SPEED'


def spike(size, at=10.0):
    """One bad pose sample, then back to normal."""
    def pose(t):
        return (size, 0.0) if at <= t < at + 0.02 else (0.0, 0.0)
    return pose


def test_single_small_spike_while_parked_does_not_trip():
    first, _ = run(spike(1.0), still, still, 30)
    assert first is None


def test_single_huge_spike_while_parked_does_not_trip():
    first, _ = run(spike(50.0), still, still, 30)
    assert first is None


def test_repeated_spikes_while_driving_do_not_trip():
    def pose(t):
        return (0.5 * t + (2.0 if int(t * 50) % 100 == 0 else 0.0), 0.0)

    first, _ = run(pose, lambda t: 0.5, still, 30)
    assert first is None


def test_small_position_step_does_not_trip():
    first, _ = run(lambda t: (0.5 if t >= 10.0 else 0.0, 0.0), still, still, 30)
    assert first is None


def test_large_lasting_jump_trips():
    first, logic = run(lambda t: (20.0 if t >= 10.0 else 0.0, 0.0), still, still, 30)
    assert first is not None and logic.tripped


def test_wheel_and_gyro_spikes_do_not_trip():
    first, _ = run(lambda t: (0.0, 0.0),
                   lambda t: 5.0 if int(t * 20) % 40 == 0 else 0.0,
                   lambda t: 3.0 if int(t * 100) % 200 == 0 else 0.0, 30)
    assert first is None
