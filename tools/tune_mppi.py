#!/usr/bin/env python3
"""Does giving MPPI more samples or a longer horizon actually help?

The control loop uses about 16 ms of its 100 ms budget, so there is room to
spend. Spending it is only worth doing if it buys something, and "more samples
must be better" is an assumption, not a result. This sweeps sample count and
horizon over a set of obstacle scenarios on the real map and reports what each
setting is worth:

* **got past** -- did the robot reach the end of the stretch at all;
* **hit** -- did any pose come within the body radius of an obstacle;
* **seconds** -- how long it took, so a setting that creeps past shows up;
* **margin** -- the smallest clearance it left, so a setting that shaves the
  obstacle shows up too;
* **wobble** -- standard deviation of the turn rate, the thing an observer
  reads as "not smooth".

Quality here is device-independent: the same arithmetic runs on the laptop and
on the robot. Timing is not -- take that from tools/bench on the Orin.

    python3 tools/tune_mppi.py                 # the default sweep
    python3 tools/tune_mppi.py --quick         # fewer scenarios, for a smoke test
"""

import argparse
import math
import os
import sys
import time

import numpy as np

from go2_navigation.local_planner import MPPI, LocalWindow, RegulatedPurePursuit
from go2_navigation.route_grid import ClearanceMap

MAP = os.path.expanduser('~/go2_maps/lab')
ROUTE = os.path.expanduser('~/go2_maps/lab_route.txt')
RADIUS = 0.34
DT = 0.1
MAX_SPEED = 0.45


def straight_stretch(cmap, length=14.0):
    """The straightest, roomiest run of the real tour: a fair place to test."""
    route = np.loadtxt(ROUTE)
    span = int(length / 0.15)
    heading = np.arctan2(*np.diff(route, axis=0).T[::-1])
    turn = np.abs((np.diff(heading) + np.pi) % (2 * np.pi) - np.pi)
    room = np.array([cmap.at(x, y) for x, y in route])
    best, score = 0, -1e9
    for i in range(0, len(route) - span, 10):
        if room[i:i + span].min() < 0.6:
            continue
        value = room[i:i + span].min() * 5.0 - turn[i:i + span - 2].sum()
        if value > score:
            best, score = i, value
    return route[best:best + span]


def blob(path, at, offset, size, seed):
    tangent = path[min(at + 3, len(path) - 1)] - path[max(at - 3, 0)]
    heading = math.atan2(tangent[1], tangent[0])
    left = np.array([-math.sin(heading), math.cos(heading)])
    centre = path[at] + offset * left
    return centre + np.random.default_rng(seed).uniform(-size, size, (60, 2))


def run(path, obstacles, samples, horizon, max_speed=MAX_SPEED, steps=700):
    window = LocalWindow(half_size=4.0, res=0.10)
    rpp = RegulatedPurePursuit(max_speed=max_speed, radius=RADIUS, dt=DT)
    mppi = MPPI(horizon=horizon, dt=DT, samples=samples, max_speed=max_speed,
                radius=RADIUS, device='cpu')

    tangent = path[3] - path[0]
    pose = [path[0, 0], path[0, 1], math.atan2(tangent[1], tangent[0])]
    v = w = 0.0
    index = 0
    margin = 9.9
    turns, took = [], 0

    for took in range(1, steps + 1):
        near = path[max(0, index - 10):index + 90]
        window.build((pose[0], pose[1]), obstacles, near)
        remaining = (len(path) - 1 - index) * 0.15
        v, w, target, arc = rpp.command(tuple(pose), v, near, min(index, 10),
                                        window, remaining)
        if not rpp.arc_is_clear(arc, window):
            goal = near[min(target, len(near) - 1)]
            command, _, _ = mppi.step(tuple(pose), v, w, window, goal)
            v, w = command if command is not None else (0.0, 0.0)

        pose[2] += w * DT
        pose[0] += v * math.cos(pose[2]) * DT
        pose[1] += v * math.sin(pose[2]) * DT
        turns.append(w)

        if len(obstacles):
            margin = min(margin, float(np.hypot(obstacles[:, 0] - pose[0],
                                                obstacles[:, 1] - pose[1]).min()))
        seg = path[index:index + 120]
        index += int(np.hypot(seg[:, 0] - pose[0], seg[:, 1] - pose[1]).argmin())
        if index >= len(path) - 3:
            break

    return {'got_past': index >= len(path) - 3, 'hit': margin < RADIUS,
            'seconds': took * DT, 'margin': margin,
            'wobble': float(np.std(turns))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--quick', action='store_true')
    ap.add_argument('--speeds', action='store_true',
                    help='sweep the speed cap instead of the sampling, which is '
                         'where the headroom in the control budget actually buys '
                         'something')
    args = ap.parse_args()

    if not (os.path.exists(MAP + '.pgm') and os.path.exists(ROUTE)):
        sys.exit('no map at %s' % MAP)
    cmap = ClearanceMap(MAP)
    path = straight_stretch(cmap)
    at = min(len(path) - 20, 27)
    print('stretch: %d points, narrowest clearance %.2f m'
          % (len(path), min(cmap.at(x, y) for x, y in path)))

    # Offsets that leave a gap the body actually fits through. Anything under
    # about 0.45 m in this 1.6 m corridor leaves a 0.2 m window once the
    # 0.34 m body is counted; refusing those is correct behaviour and the A*
    # tier, which this harness does not run, is what handles them.
    offsets = (0.45, 0.60) if args.quick else (0.45, 0.55, 0.65)
    sizes = (0.20,) if args.quick else (0.15, 0.22)
    seeds = (0,) if args.quick else (0, 1)
    scenarios = [blob(path, at, off * side, size, seed)
                 for off in offsets for size in sizes for seed in seeds
                 for side in (1, -1)]
    print('%d obstacle scenarios\n' % len(scenarios))

    if args.speeds:
        combos = [(800, 2.0, v) for v in (0.35, 0.45, 0.55, 0.65, 0.80)]
    else:
        sample_counts = (320, 2048) if args.quick else (320, 800, 2048, 8192)
        horizons = (2.0,) if args.quick else (1.5, 2.0, 3.0)
        combos = [(k, h, MAX_SPEED) for h in horizons for k in sample_counts]

    print('%7s %8s %6s | %8s %5s | %8s %8s %8s %8s'
          % ('samples', 'horizon', 'v max', 'got past', 'hit', 'seconds', 'margin',
             'wobble', 'cpu ms'))
    print('-' * 86)
    for samples, horizon, speed in combos:
            results, clock = [], 0.0
            for obstacles in scenarios:
                start = time.perf_counter()
                results.append(run(path, obstacles, samples, horizon, speed))
                clock += time.perf_counter() - start
            got = sum(r['got_past'] for r in results)
            hits = sum(r['hit'] for r in results)
            print('%7d %8.1f %6.2f | %5d/%-2d %5d | %8.1f %8.2f %8.3f %8.1f'
                  % (samples, horizon, speed, got, len(results), hits,
                     np.mean([r['seconds'] for r in results]),
                     np.mean([r['margin'] for r in results]),
                     np.mean([r['wobble'] for r in results]),
                     clock / len(results) * 1000 / 100))


if __name__ == '__main__':
    main()
