"""The error model that makes simulated leg odometry behave like a real one."""

import math

import numpy as np


def integrate(vx_series, wz_series, dt, scale=0.94, yaw_bias_deg_s=0.3,
              yaw_walk_deg_sqrt_s=0.0, seed=0):
    """Same integration as OdomDegrader.on_odom, without ROS in the way."""
    rng = np.random.default_rng(seed)
    x = y = yaw = 0.0
    bias = math.radians(yaw_bias_deg_s)
    walk = math.radians(yaw_walk_deg_sqrt_s)
    for vx, wz in zip(vx_series, wz_series):
        v = vx * scale
        yaw += (wz + bias) * dt
        if walk:
            yaw += walk * math.sqrt(dt) * rng.normal()
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
    return x, y, yaw


def test_scale_error_shortens_a_straight_run():
    n, dt = 200, 0.05                      # 10 s at 0.2 m/s = 2 m
    x, y, _ = integrate([0.2] * n, [0.0] * n, dt, scale=0.9, yaw_bias_deg_s=0.0)
    assert abs(math.hypot(x, y) - 1.8) < 0.01      # 10 % short, as asked


def test_heading_bias_bends_a_straight_run():
    """A heading bias is worse than a scale error: it rotates all later motion."""
    n, dt = 400, 0.05                      # 20 s
    x, y, yaw = integrate([0.2] * n, [0.0] * n, dt, scale=1.0, yaw_bias_deg_s=1.0)
    assert abs(math.degrees(yaw) - 20.0) < 0.5     # 1 deg/s for 20 s
    # The path length is preserved, but the endpoint has swung sideways.
    assert abs(math.hypot(x, y) - 4.0) < 0.05
    assert y > 0.6


def test_zero_error_reproduces_the_input():
    n, dt = 100, 0.05
    x, y, yaw = integrate([0.3] * n, [0.0] * n, dt, scale=1.0, yaw_bias_deg_s=0.0)
    assert abs(x - 1.5) < 1e-6
    assert abs(y) < 1e-9
    assert abs(yaw) < 1e-9


def test_random_walk_is_seeded_and_reproducible():
    args = dict(dt=0.05, scale=1.0, yaw_bias_deg_s=0.0, yaw_walk_deg_sqrt_s=1.0)
    a = integrate([0.2] * 200, [0.0] * 200, seed=7, **args)
    b = integrate([0.2] * 200, [0.0] * 200, seed=7, **args)
    c = integrate([0.2] * 200, [0.0] * 200, seed=8, **args)
    assert a == b                            # same seed, same run
    assert a != c                             # different seed, different run


def test_turning_is_reproduced_when_unbiased():
    """With no bias the integrated heading must match the commanded rate."""
    n, dt = 200, 0.05
    _, _, yaw = integrate([0.0] * n, [0.4] * n, dt, scale=1.0, yaw_bias_deg_s=0.0)
    assert abs(yaw - 0.4 * n * dt) < 1e-9
