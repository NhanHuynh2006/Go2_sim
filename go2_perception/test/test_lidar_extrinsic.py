#!/usr/bin/env python3
"""The LiDAR-to-LiDAR calibration recovers a mount it was not told about.

A synthetic room -- floor, four walls, a pillar and two boxes, so no heading
is ambiguous -- is sampled once as the calibrated sensor sees it (in
base_link) and once, independently, as the new sensor sees it (in its own
frame, through a mount chosen here). The calibration has to find that mount,
including a sensor fitted almost backwards, which is exactly the case a
local ICP gets confidently wrong.
"""

import math

import numpy as np
import pytest

pytest.importorskip('go2_localization.scan_match')

from go2_perception import camera_geometry as cg  # noqa: E402
from go2_perception.lidar_extrinsic import calibrate, rotation_between  # noqa: E402

FLOOR_Z = -0.31


def room(rng, n=60000):
    """Points on a 7 x 5 m room's surfaces, base_link coordinates."""
    parts = []
    xy = rng.uniform([-3.0, -2.0], [4.0, 3.0], (n // 3, 2))
    parts.append(np.column_stack([xy, np.full(len(xy), FLOOR_Z)]))
    for x0, x1, y0, y1 in ((-3, 4, -2, -2), (-3, 4, 3, 3), (-3, -3, -2, 3), (4, 4, -2, 3)):
        k = n // 10
        u = rng.uniform(0, 1, k)
        z = rng.uniform(FLOOR_Z, 1.8, k)
        parts.append(np.column_stack([x0 + (x1 - x0) * u, y0 + (y1 - y0) * u, z]))
    for cx, cy, sx, sy, sz in ((1.5, 1.0, 0.25, 0.25, 1.8), (-1.2, -1.0, 0.6, 0.4, 0.5),
                               (2.5, -1.2, 0.5, 0.8, 0.8)):
        k = n // 20
        face = rng.integers(0, 4, k)
        u = rng.uniform(-1, 1, k)
        z = rng.uniform(FLOOR_Z, FLOOR_Z + sz, k)
        x = np.where(face < 2, cx + sx * np.sign(face - 0.5), cx + sx * u)
        y = np.where(face < 2, cy + sy * u, cy + sy * np.sign(face - 2.5))
        parts.append(np.column_stack([x, y, z]))
    pts = np.vstack(parts)
    return pts + rng.normal(0.0, 0.01, pts.shape)


def test_rotation_between_is_exact():
    a, b = np.array([0.1, -0.2, 0.97]), np.array([0.0, 0.0, 1.0])
    r = rotation_between(a, b)
    assert np.allclose(r @ (a / np.linalg.norm(a)), b, atol=1e-9)
    assert np.allclose(r @ r.T, np.eye(3), atol=1e-9)


@pytest.mark.parametrize('mount', [
    {'x': 0.05, 'y': -0.02, 'z': 0.22, 'roll': 0.03, 'pitch': -0.05, 'yaw': math.radians(170)},
    {'x': -0.10, 'y': 0.04, 'z': 0.18, 'roll': -0.02, 'pitch': 0.04, 'yaw': math.radians(-35)},
])
def test_recovers_mount_including_backwards(mount):
    rng = np.random.default_rng(3)
    target = room(rng)
    seen = room(rng)
    r_true, t_true = cg.extrinsic_matrices(mount)
    # the new sensor's own frame: invert base <- sensor
    source = (seen - t_true) @ r_true
    source = source[np.linalg.norm(source, axis=1) > 0.4]

    r, t, report = calibrate(target, source)

    assert np.linalg.norm(t - t_true) < 0.03, report
    angle = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(r.T @ r_true) - 1) / 2))))
    assert angle < 0.7, (angle, report)
    assert report['icp_rmse_cm'] < 3.0
