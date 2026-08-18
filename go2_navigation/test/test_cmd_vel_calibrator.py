"""Velocity calibration: it may scale a command, never exceed the gait limits."""

import math


def calibrate(vx, wz, kl=2.44, ka=1.70, max_l=0.30, max_a=0.50, min_l=0.06):
    """Same arithmetic as CmdVelCalibrator.on_cmd."""
    v = vx * kl
    if 0.0 < abs(v) < min_l:
        v = math.copysign(min_l, v)
    v = max(-max_l, min(max_l, v))
    w = max(-max_a, min(max_a, wz * ka))
    return v, w


def test_a_command_is_scaled_up_to_compensate_slip():
    v, w = calibrate(0.10, 0.10)
    assert abs(v - 0.244) < 1e-9
    assert abs(w - 0.170) < 1e-9


def test_output_never_exceeds_the_gait_limits():
    for vx, wz in [(1.0, 1.0), (0.5, 0.9), (-1.0, -1.0), (0.3, 0.5)]:
        v, w = calibrate(vx, wz)
        assert abs(v) <= 0.30 + 1e-12
        assert abs(w) <= 0.50 + 1e-12


def test_zero_stays_zero():
    """A stop command must not be turned into creeping motion by min_linear."""
    assert calibrate(0.0, 0.0) == (0.0, 0.0)


def test_tiny_commands_are_raised_to_the_gait_floor():
    v, _ = calibrate(0.01, 0.0)       # 0.0244 scaled, below the floor
    assert abs(v - 0.06) < 1e-12


def test_sign_is_preserved_in_both_axes():
    v, w = calibrate(-0.05, -0.2)
    assert v < 0 and w < 0
    v, w = calibrate(0.05, 0.2)
    assert v > 0 and w > 0
