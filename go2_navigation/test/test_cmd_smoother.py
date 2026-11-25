"""cmd_smoother.Smoother: limits, curvature, timeout -- what the gait needs."""
import math

from go2_navigation.cmd_smoother import Smoother


def run(sm, seconds, dt=0.02, t0=0.0, feed=None):
    t, out = t0, []
    while t < t0 + seconds - 1e-9:
        if feed:
            sm.command(feed, t)
        out.append(sm.step(dt, t))
        t += dt
    return out, t


def test_acceleration_is_limited():
    sm = Smoother()
    out, _ = run(sm, 0.5, feed=(1.0, 0.0, 0.0))
    steps = [b[0] - a[0] for a, b in zip(out, out[1:])]
    assert max(steps) <= 0.6 * 0.02 + 1e-9
    assert abs(out[-1][0] - 0.6 * 0.5) < 0.02


def test_a_flapping_planner_becomes_a_smooth_speed():
    """0 / 0.3 / 0 / 0.3 m/s every 0.1 s -- the stutter of 2026-09-16."""
    sm = Smoother()
    t, vs = 0.0, []
    for k in range(40):
        target = 0.3 if k % 2 else 0.0
        out, t = run(sm, 0.1, t0=t, feed=(target, 0.0, 0.0))
        vs += [o[0] for o in out]
    jumps = [abs(b - a) for a, b in zip(vs, vs[1:])]
    assert max(jumps) <= 1.0 * 0.02 + 1e-9          # never more than the decel limit per step
    assert max(vs) < 0.15                            # it never reaches the flicker's peak


def test_turn_keeps_its_curvature_while_building_up():
    sm = Smoother()
    out, _ = run(sm, 0.3, feed=(0.5, 0.0, 0.5))
    for vx, _, wz in out[1:]:
        assert abs(vx - wz) < 1e-6                   # w / v stays 1 (radius 1 m) throughout


def test_input_lost_means_brake_not_freeze():
    sm = Smoother()
    out, t = run(sm, 2.0, feed=(0.6, 0.0, 0.0))
    assert abs(out[-1][0] - 0.6) < 1e-6
    out, t = run(sm, 0.4, t0=t)                     # still within the timeout: holds
    assert abs(out[-1][0] - 0.6) < 1e-6
    out, t = run(sm, 1.0, t0=t)
    speeds = [o[0] for o in out]
    assert speeds[-1] == 0.0
    drops = [a - b for a, b in zip(speeds, speeds[1:])]
    assert max(drops) <= 1.0 * 0.02 + 1e-9           # braked at the decel limit


def test_deadband_and_saturation():
    sm = Smoother()
    sm.command((0.01, 0.0, 5.0), 0.0)
    assert sm.target[0] == 0.0 and math.isclose(sm.target[2], 0.8)
