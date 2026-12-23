"""lidar_core on a synthetic site: odometry, initialisation, tracking, refusal.

Needs kiss-icp (skipped without it). On the laptop, run it in a venv that has
it; on the robot: pip3 install --user kiss-icp.
"""
import importlib.util
import math

import numpy as np
import pytest

from go2_localization.lidar_core import (LidarOdometry, MapLocalizer, orthonormal, rot_z,
                                         transform)

# A marker, not a module-level importorskip: raised at import, that skip took
# every other test file in this directory down with it under the ROS pytest
# plugins (23 tests collected as "1 skipped").
pytestmark = pytest.mark.skipif(importlib.util.find_spec('kiss_icp') is None,
                                reason='kiss-icp is not installed')

RNG = np.random.default_rng(3)


def site(seed=0, n_boxes=14, size=(30.0, 16.0)):
    """A walled yard with some boxes (benches, planters) in it, as a dense cloud."""
    rng = np.random.default_rng(seed)
    w, h = size
    pts = []

    def wall(x0, y0, x1, y1, top=2.0):
        L = math.hypot(x1 - x0, y1 - y0)
        n = int(L * 60)
        t = rng.uniform(0, 1, n)
        z = rng.uniform(0.0, top, n)
        pts.append(np.column_stack([x0 + t * (x1 - x0), y0 + t * (y1 - y0), z]))

    for a, b in (((0, 0), (w, 0)), ((w, 0), (w, h)), ((w, h), (0, h)), ((0, h), (0, 0))):
        wall(*a, *b)
    for _ in range(n_boxes):
        cx, cy = rng.uniform(2, w - 2), rng.uniform(2, h - 2)
        sx, sy, top = rng.uniform(0.3, 1.2), rng.uniform(0.3, 1.2), rng.uniform(0.4, 1.2)
        wall(cx - sx, cy - sy, cx + sx, cy - sy, top)
        wall(cx + sx, cy - sy, cx + sx, cy + sy, top)
        wall(cx + sx, cy + sy, cx - sx, cy + sy, top)
        wall(cx - sx, cy + sy, cx - sx, cy - sy, top)
    floor = np.column_stack([rng.uniform(0, w, 60000), rng.uniform(0, h, 60000), np.zeros(60000)])
    pts.append(floor)
    return np.vstack(pts)


def scan(world, T_map_base, max_range=15.0, noise=0.02, keep=0.35):
    """What a 360 deg LiDAR at the base sees: points in range, in base_link, thinned."""
    base = transform(np.linalg.inv(T_map_base), world)
    r = np.hypot(base[:, 0], base[:, 1])
    base = base[(r > 0.4) & (r < max_range)]
    base = base[RNG.uniform(0, 1, len(base)) < keep]
    return base + RNG.normal(0, noise, base.shape)


def pose(x, y, yaw, z=0.32):
    T = rot_z(yaw)
    T[:3, 3] = (x, y, z)
    return T


def walk(n=60):
    """A curved walk through the yard, one pose per 0.1 s at ~0.7 m/s."""
    out = []
    x, y, yaw = 4.0, 4.0, 0.0
    for k in range(n):
        yaw += 0.02 if k > n // 2 else 0.0
        x += 0.07 * math.cos(yaw)
        y += 0.07 * math.sin(yaw)
        out.append(pose(x, y, yaw))
    return out


def test_lidar_odometry_follows_a_walk():
    world = site()
    truth = walk()
    lio = LidarOdometry()
    for T in truth:
        est = lio.update(scan(world, T))
    # KISS-ICP starts at identity on the first scan: compare motion since then
    rel_truth = np.linalg.inv(truth[0]) @ truth[-1]
    assert np.linalg.norm(rel_truth[:2, 3] - est[:2, 3]) < 0.25
    yaw_err = math.atan2(est[1, 0], est[0, 0]) - math.atan2(rel_truth[1, 0], rel_truth[0, 0])
    assert abs(math.degrees(yaw_err)) < 2.0


def test_localiser_initialises_from_a_rough_guess_and_tracks_through_drift():
    world = site()
    truth = walk(80)
    loc = MapLocalizer(world, max_range=15.0)
    drift = rot_z(math.radians(4.0))                   # odometry 4 deg and 0.3 m off...
    drift[:3, 3] = (0.3, -0.2, 0.0)
    odom = [drift @ T for T in truth]
    for T_o, T in zip(odom[:3], truth[:3]):
        loc.stack.append((T_o, scan(world, T)))
    guess = orthonormal(pose(truth[2][0, 3] + 0.8, truth[2][1, 3] - 0.6, math.radians(15)))
    assert loc.initialise(guess, odom[2])
    errors = []
    for k in range(3, len(truth)):
        extra = rot_z(math.radians(0.05 * k))          # ...and drifting further while walking
        T_o = extra @ odom[k]
        loc.update(scan(world, truth[k]), T_o)
        est = loc.pose(T_o)
        errors.append(math.hypot(est[0, 3] - truth[k][0, 3], est[1, 3] - truth[k][1, 3]))
    assert loc.healthy
    assert np.median(errors) < 0.10 and max(errors) < 0.35


def test_localiser_refuses_a_map_of_somewhere_else():
    # a different yard, and not sharing a corner with this one at the origin
    here = site(seed=0)
    elsewhere = site(seed=7, size=(24.0, 21.0)) + np.array([-6.0, -9.0, 0.0])
    truth = walk(6)
    loc = MapLocalizer(elsewhere, max_range=15.0)
    for T in truth[:4]:
        loc.stack.append((T, scan(here, T)))
    ok = loc.initialise(truth[3].copy(), truth[3])
    assert not ok, loc.last
    assert not loc.healthy
