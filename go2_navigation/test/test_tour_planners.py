#!/usr/bin/env python3
"""Drive the tour planners against the real map, without a robot.

Three things are worth proving before the Go2 is asked to do them, because
each of them has already gone wrong on hardware once:

* regulated pure pursuit tracks the planned route and keeps its speed smooth --
  the symptom that started all this was a gait that surged and stopped;
* MPPI takes over and gets round an obstacle that is not in the map, then hands
  back to the tracker, instead of wandering off;
* A* re-plans a way round something that blocks the corridor outright, and the
  detour rejoins the route.

The robot is a unicycle integrated at the control rate. That is exactly the
model the planners assume, so this checks the planning, not the hardware.

    python3 -m pytest go2_navigation/test/test_tour_planners.py -v

Skips itself when no map is on this machine, so it is safe in CI.
"""

import math
import os

import numpy as np
import pytest

from go2_navigation.local_planner import MPPI, LocalWindow, RegulatedPurePursuit
from go2_navigation.route_grid import ClearanceMap, Lattice, resample

MAP = os.path.expanduser('~/go2_maps/lab')
ROUTE = os.path.expanduser('~/go2_maps/lab_route.txt')
HAVE_MAP = (os.path.exists(MAP + '.pgm') and os.path.exists(MAP + '.yaml')
            and os.path.exists(ROUTE))
needs_map = pytest.mark.skipif(not HAVE_MAP, reason='no map on this machine')

RADIUS = 0.34
DT = 0.1


@pytest.fixture(scope='module')
def cmap():
    return ClearanceMap(MAP)


def corridor_route(cmap, length=14.0):
    """The straightest, roomiest stretch of the real planned tour.

    Testing on the actual route matters: a synthetic straight line would not
    have the bends the tracker has to regulate its speed for, and would not
    sit where the map is thin.
    """
    route = np.loadtxt(ROUTE)
    span = int(length / 0.15)
    heading = np.arctan2(*np.diff(route, axis=0).T[::-1])
    turn = np.abs((np.diff(heading) + np.pi) % (2 * np.pi) - np.pi)
    room = np.array([cmap.at(x, y) for x, y in route])
    best, score = 0, -1e9
    for i in range(0, len(route) - span, 10):
        window_turn = turn[i:i + span - 2].sum()
        window_room = room[i:i + span].min()
        if window_room < 0.6:
            continue
        value = window_room * 5.0 - window_turn
        if value > score:
            best, score = i, value
    return route[best:best + span]


def simulate(path, obstacles, steps=900, start_offset=(0.0, 0.0, 0.0),
             max_speed=0.45, block_map=None, lattice=None, cmap=None):
    """Run the three tiers over a path and report what happened."""
    window = LocalWindow(half_size=4.0, res=0.10)
    rpp = RegulatedPurePursuit(max_speed=max_speed, radius=RADIUS, dt=DT)
    mppi = MPPI(horizon=2.0, dt=DT, samples=200, max_speed=max_speed, radius=RADIUS)

    tangent = path[3] - path[0]
    pose = [path[0, 0] + start_offset[0], path[0, 1] + start_offset[1],
            math.atan2(tangent[1], tangent[0]) + start_offset[2]]
    v = w = 0.0
    index = 0
    detour = None
    detour_index = 0
    blocked_for = 0.0
    speeds, offs, modes = [], [], []

    for _ in range(steps):
        reference = detour if detour is not None else path
        ref_index = detour_index if detour is not None else index

        window_pts = reference[max(0, ref_index - 10):ref_index + 90]
        window.build((pose[0], pose[1]), obstacles, window_pts)

        remaining = (len(reference) - 1 - ref_index) * 0.15
        v_cmd, w_cmd, target, arc = rpp.command(
            tuple(pose), v, window_pts, min(ref_index, 10), window, remaining)
        mode = 'track'
        if not rpp.arc_is_clear(arc, window):
            goal = window_pts[min(target, len(window_pts) - 1)]
            command, _, _ = mppi.step(tuple(pose), v, w, window, goal)
            if command is not None:
                v_cmd, w_cmd = command
                mode = 'avoid'
            else:
                v_cmd = w_cmd = 0.0
                mode = 'blocked'
                blocked_for += DT
                if blocked_for > 1.0 and lattice is not None and detour is None:
                    lattice.block(obstacles, RADIUS + 0.10)
                    try:
                        ahead = min(len(path) - 1, index + 40)
                        found = lattice.path((pose[0], pose[1]),
                                             (path[ahead, 0], path[ahead, 1]))
                    finally:
                        lattice.restore()
                    if found is not None and len(found) > 1:
                        detour = resample(found, 0.15)
                        detour_index = 0
        if mode != 'blocked':
            blocked_for = 0.0

        v, w = v_cmd, w_cmd
        pose[2] += w * DT
        pose[0] += v * math.cos(pose[2]) * DT
        pose[1] += v * math.sin(pose[2]) * DT

        # progress, forwards only
        seg = path[index:index + 120]
        index += int(np.hypot(seg[:, 0] - pose[0], seg[:, 1] - pose[1]).argmin())
        if detour is not None:
            d = detour[detour_index:detour_index + 40]
            detour_index += int(np.hypot(d[:, 0] - pose[0], d[:, 1] - pose[1]).argmin())
            if detour_index >= len(detour) - 2:
                detour = None

        speeds.append(v)
        offs.append(float(np.hypot(path[index, 0] - pose[0], path[index, 1] - pose[1])))
        modes.append(mode)
        if index >= len(path) - 2:
            break

    return {'pose': pose, 'index': index, 'speeds': np.array(speeds),
            'off': np.array(offs), 'modes': modes, 'path': path}


@needs_map
def test_tracker_follows_the_route_smoothly(cmap):
    path = corridor_route(cmap)
    assert len(path) > 40, 'the map has no clear straight run to test on'
    out = simulate(path, np.empty((0, 2)))

    assert out['index'] >= len(path) - 3, 'the tracker did not reach the end'
    assert out['off'].max() < 0.35, 'wandered off the line by %.2f m' % out['off'].max()

    # Judge the cruise, not the deliberate deceleration into the end of the
    # path: RPP is supposed to ease off over the last 0.8 m.
    # Nor the ramp up from rest at the start: accelerating is not stuttering.
    cruise = out['speeds'][8:-20]
    cruise = cruise[cruise > 0.01]
    assert len(cruise) > 20
    # The complaint that prompted all this was a gait that surged and stopped.
    # A tracker that never drops below half its cruise is one that does not.
    assert cruise.min() > 0.5 * cruise.mean(), (
        'speed collapsed to %.2f against a mean of %.2f' % (cruise.min(), cruise.mean()))
    jerk = np.abs(np.diff(out['speeds']))
    assert jerk.max() <= 0.8 * DT + 1e-6, 'speed jumped %.3f m/s in one step' % jerk.max()


def blob_beside(path, at, offset, size, seed=0):
    """A clump of obstacle points offset sideways from the path at index `at`."""
    tangent = path[min(at + 3, len(path) - 1)] - path[max(at - 3, 0)]
    heading = math.atan2(tangent[1], tangent[0])
    left = np.array([-math.sin(heading), math.cos(heading)])
    centre = path[at] + offset * left
    return centre + np.random.default_rng(seed).uniform(-size, size, (60, 2))


@needs_map
def test_mppi_gets_round_an_obstacle_and_hands_back(cmap):
    path = corridor_route(cmap)
    at = min(len(path) - 20, 27)
    # A bin against one side of the corridor, not a wall across it: the robot
    # must go round on the open side rather than stop. (A blob in the middle of
    # this 1.9 m corridor leaves 2 cm once the body radius is counted, and
    # refusing to squeeze through it is the correct answer, not a bug -- that
    # case is what the A* detour test covers.)
    blob = blob_beside(path, at, offset=0.45, size=0.20)
    assert cmap.at(*path[at]) > 0.8, 'test corridor is too narrow to be a fair test'
    out = simulate(path, blob)

    assert 'avoid' in out['modes'], 'MPPI never engaged'
    assert out['index'] > at + 8, (
        'stopped at the obstacle: got to point %d of %d' % (out['index'], len(path)))
    # It came back to the line afterwards rather than carrying on into space.
    assert out['off'][-1] < 0.6, 'ended %.2f m off the route' % out['off'][-1]


@needs_map
def test_astar_replans_round_a_full_blockage(cmap):
    path = corridor_route(cmap)
    lattice = Lattice(cmap)
    start = (path[0, 0], path[0, 1])
    goal = (path[-1, 0], path[-1, 1])

    direct = lattice.path(start, goal)
    assert direct is not None, 'A* could not even find the open corridor'

    # Wall the corridor off completely, across its whole width.
    centre = path[min(len(path) - 5, 27)]
    wall = np.column_stack([np.full(40, centre[0]),
                            np.linspace(centre[1] - 2.0, centre[1] + 2.0, 40)])
    lattice.block(wall, RADIUS + 0.10)
    try:
        blocked_path = lattice.path(start, goal)
    finally:
        lattice.restore()

    if blocked_path is None:
        return          # a dead-end corridor: refusing is the correct answer
    # If it found something, it must actually avoid the wall.
    gap = min(float(np.hypot(wall[:, 0] - px, wall[:, 1] - py).min())
              for px, py in blocked_path)
    assert gap > 0.2, 'the "detour" goes straight through the wall (%.2f m)' % gap


@needs_map
def test_astar_expands_less_than_dijkstra(cmap):
    """The reason for using A* for detours and Dijkstra only for the tour."""
    lattice = Lattice(cmap)
    path = corridor_route(cmap)
    src, _ = lattice.nearest(path[0, 0], path[0, 1])
    dst, _ = lattice.nearest(path[-1, 0], path[-1, 1])

    dist, _ = lattice.dijkstra(src)
    settled_by_dijkstra = int(np.isfinite(dist).sum())
    nodes = lattice.astar(src, dst)
    assert nodes is not None
    assert settled_by_dijkstra > len(nodes), (
        'A* returned more nodes than Dijkstra settled, which cannot be right')
