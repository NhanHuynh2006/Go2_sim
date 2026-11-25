"""scan_match on a synthetic room: the matcher must undo a known offset.

The room has the property that broke plain ICP on the real corridor: long
straight walls plus clutter near the robot, so a scan fits "almost" at many
wrong poses.
"""
import math

import numpy as np

from go2_localization.scan_match import (PlanarMap, apply, global_match, icp, match,
                                         se2, se2_params)

RNG = np.random.default_rng(1)


def room():
    """A 20 x 6 m corridor with columns and a cluttered patch, as 3-D points."""
    pts = []
    for x in np.arange(0, 20, 0.02):
        pts += [(x, 0.0), (x, 6.0)]
    for y in np.arange(0, 6, 0.02):
        pts += [(0.0, y), (20.0, y)]
    for cx in (4.0, 8.0, 12.0, 16.0):                 # columns along one wall
        for a in np.linspace(0, 2 * math.pi, 40):
            pts.append((cx + 0.2 * math.cos(a), 1.0 + 0.2 * math.sin(a)))
    pts += list(RNG.uniform([2, 3], [4, 5], size=(300, 2)))   # a bush
    pts = np.array(pts)
    z = RNG.uniform(0.2, 1.2, len(pts))              # between knee and head
    floor = np.c_[RNG.uniform([0, 0], [20, 6], size=(3000, 2)), np.zeros(3000)]
    return np.vstack([np.c_[pts, z], floor])


def scan_from(world, robot, reach=6.0):
    """What a robot at `robot` (x, y) sees of the walls, in a frame rotated and
    shifted by a known transform - the 'odom' frame of the test."""
    near = world[np.linalg.norm(world[:, :2] - robot, axis=1) < reach]
    near = near[(near[:, 2] > 0.15) & (near[:, 2] < 1.5)][:, :2]
    return near + RNG.normal(0, 0.01, near.shape)


def test_icp_polishes_a_small_offset():
    world = room()
    target = PlanarMap(world, floor_z=0.0)
    robot = np.array([10.0, 3.0])
    scan = scan_from(world, robot)
    off = se2(0.05, -0.04, math.radians(1.0))
    # the scan is moved by inv(off); starting from a guess of identity, the
    # transform that puts it back on the walls is `off`
    m, fit, rmse = icp(target, apply(np.linalg.inv(off), scan), np.eye(3))
    x, y, yaw = se2_params(m @ np.linalg.inv(off))
    assert math.hypot(x, y) < 0.02 and abs(yaw) < math.radians(0.2), (x, y, math.degrees(yaw))
    assert fit > 0.9 and rmse < 0.03


def test_match_undoes_half_a_metre_and_ten_degrees():
    world = room()
    target = PlanarMap(world, floor_z=0.0)
    robot = np.array([6.0, 3.0])
    scan = scan_from(world, robot)
    # the scan is where the robot thinks it is; the truth is identity
    guess = se2(*robot, 0) @ se2(0.4, -0.3, math.radians(10)) @ se2(-robot[0], -robot[1], 0)
    m, score, fit, rmse = match(target, scan, guess, apply(guess, robot[None])[0])
    x, y, yaw = se2_params(m)
    assert math.hypot(x, y) < 0.05 and abs(yaw) < math.radians(0.5), (x, y, math.degrees(yaw))
    assert fit > 0.9


def test_global_match_finds_the_heading_from_180_degrees_off():
    world = room()
    target = PlanarMap(world, floor_z=0.0)
    robot = np.array([14.0, 2.5])
    scan = scan_from(world, robot)
    guess = se2(*robot, 0) @ se2(0.5, 0.4, math.pi) @ se2(-robot[0], -robot[1], 0)
    m, score, fit, rmse = global_match(target, scan, guess, apply(guess, robot[None])[0])
    x, y, yaw = se2_params(m)
    assert math.hypot(x, y) < 0.05 and abs(yaw) < math.radians(0.5), (x, y, math.degrees(yaw))
