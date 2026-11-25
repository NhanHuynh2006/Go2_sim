#!/usr/bin/env python3
"""terrain_map.TerrainGrid on a real walk: how much of known-good ground it flags.

    python3 tools/eval/eval_terrain.py ~/go2_eval/yard_walk.npz

The robot walked this route without stumbling, so every cell flagged on it
within 1.5 m ahead is a false positive of the kind that would stop a tour.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'go2_navigation'))
from go2_navigation.terrain_map import TerrainGrid          # noqa: E402


def quat_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    d = np.load(sys.argv[1])
    times, lengths, od = d['times'], d['lengths'], d['odom']
    starts = np.concatenate([[0], np.cumsum(lengths)])
    pts = d['points'].astype(np.float64)
    grid = TerrainGrid(size=6.0)
    rows = []
    for i in range(20, len(times), 40):
        placed = []
        for j in range(i - 14, i + 1):
            k = min(np.searchsorted(od[:, 0], times[j]), len(od) - 1)
            R, p = quat_R(od[k, 4:8]), od[k, 1:4]
            sc = pts[starts[j]:starts[j + 1]]
            r = np.hypot(sc[:, 0], sc[:, 1])
            sc = sc[(r > 0.3) & (r < 3.5) & (sc[:, 2] < 0.3)]
            placed.append(sc @ R.T + p)
        k = min(np.searchsorted(od[:, 0], times[i]), len(od) - 1)
        R, p = quat_R(od[k, 4:8]), od[k, 1:4]
        bad, info = grid.evaluate(np.vstack(placed), (p[0], p[1]), p[2] - 0.32)
        yaw = math.atan2(R[1, 0], R[0, 0])
        rel = bad - p[:2]
        c, s = math.cos(-yaw), math.sin(-yaw)
        fx, fy = c * rel[:, 0] - s * rel[:, 1], s * rel[:, 0] + c * rel[:, 1]
        in_path = int(((fx > 0.3) & (fx < 1.5) & (np.abs(fy) < 0.35)).sum())
        rows.append((times[i] - times[0], len(bad), in_path, info['steps'], info['drops'], info['steep']))
    rows = np.array(rows)
    print('frames %d | flagged cells per frame: median %d p90 %d | in the 1.5 m corridor ahead: '
          'frames with any %d (%.0f %%), max %d | steps/drops/steep medians %d/%d/%d'
          % (len(rows), np.median(rows[:, 1]), np.percentile(rows[:, 1], 90), (rows[:, 2] > 0).sum(),
             100 * (rows[:, 2] > 0).mean(), rows[:, 2].max(), np.median(rows[:, 3]),
             np.median(rows[:, 4]), np.median(rows[:, 5])))
    worst = rows[np.argsort(-rows[:, 2])[:5]]
    print('worst frames (t, flagged, ahead, steps, drops, steep):', worst.astype(int).tolist())


if __name__ == '__main__':
    main()
