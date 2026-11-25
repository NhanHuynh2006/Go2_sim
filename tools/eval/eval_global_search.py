#!/usr/bin/env python3
"""Localising with no guess: lidar_core.search_whole_map on a real walk.

    <venv>/python tools/eval/eval_global_search.py ~/go2_eval/yard_walk.npz ~/go2_maps/yard_robot.pcd \
        [--wrong-map ~/go2_maps/lab2_robot.pcd]

At several moments of the walk the localiser is started with nothing but the
last few scans. Reports where it put the robot against the SLAM reference, and
how long it took. With --wrong-map the same scans are searched on a map of a
different place, where the only correct answer is "not found".
"""
import argparse
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'go2_localization'))
sys.path.insert(0, os.path.dirname(__file__))
from eval_map_localizer import odom_origin, read_pcd, truth_at        # noqa: E402
from go2_localization.lidar_core import LidarOdometry, MapLocalizer, search_whole_map   # noqa: E402
from go2_localization.scan_match import PlanarMap                     # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dataset')
    ap.add_argument('map')
    ap.add_argument('--wrong-map')
    ap.add_argument('--at', default='300,700,1100,1500')
    args = ap.parse_args()
    data = np.load(args.dataset)
    kf = np.load(args.dataset.replace('yard_walk.npz', 'yard_keyframes.npy'))
    od = data['odom']
    times, lengths = data['times'], data['lengths']
    starts = np.concatenate([[0], np.cumsum(lengths)])
    pts = data['points'].astype(np.float64)
    maps = [('right map', read_pcd(args.map))]
    if args.wrong_map:
        maps.append(('WRONG map', read_pcd(args.wrong_map)))
    at = [int(a) for a in args.at.split(',')]
    lio = LidarOdometry()
    odoms = {}
    for i in range(max(at) + 1):
        T = lio.update(pts[starts[i]:starts[i + 1]])
        if any(a - 4 <= i <= a for a in at):
            odoms[i] = T
    for name, mp in maps:
        loc_proto = MapLocalizer(mp)
        planar = PlanarMap(mp, loc_proto.map_floor)
        for a in at:
            loc = MapLocalizer.__new__(MapLocalizer)
            loc.__dict__.update(loc_proto.__dict__)
            loc.stack = type(loc_proto.stack)(maxlen=loc_proto.stack.maxlen)
            loc.T_map_odom, loc.failures, loc.last = None, 0, {}
            for i in range(a - 4, a + 1):
                loc.stack.append((odoms[i], pts[starts[i]:starts[i + 1]]))
            t0 = time.perf_counter()
            ok = search_whole_map(loc, planar, odoms[a])
            dt = time.perf_counter() - t0
            if not ok:
                print('%-9s frame %4d: not found (best fitness %.2f) in %.1f s' % (name, a, loc.last.get('fitness', 0), dt))
                continue
            P = loc.pose(odoms[a])
            x, y, yaw = truth_at(kf, times[a], odom_origin(od))
            print('%-9s frame %4d: found, error %.2f m %.1f deg, fitness %.2f, in %.1f s'
                  % (name, a, math.hypot(P[0, 3] - x, P[1, 3] - y),
                     math.degrees((math.atan2(P[1, 0], P[0, 0]) - yaw + math.pi) % (2 * math.pi) - math.pi),
                     loc.last.get('fitness', 0), dt))


if __name__ == '__main__':
    main()
