#!/usr/bin/env python3
"""Quick look at a 3-D map without opening a viewer: render it to a PNG.

    python3 tools/view_map.py ~/go2_maps/lab.pcd            # -> lab_view.png
    python3 tools/view_map.py ~/go2_maps/lab.pcd --max-height 2.5

Three panels: from above, from the side, and one perspective, coloured by
height above the floor (the floor itself grey, since it is under everything).
`--elev/--azim` turn the perspective camera. For turning it around by hand instead, this
machine has CloudCompare: `CloudCompare ~/go2_maps/lab.pcd`.

The trajectory next to the .pcd (<name>.tum, written by tools/odom_map.py) is
drawn on top when it exists, so it is obvious which part of the map the robot
actually walked and which it only saw from a distance.
"""
import argparse
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt          # noqa: E402
import numpy as np                       # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pcd_to_grid import find_floor, read_pcd    # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('pcd')
    ap.add_argument('-o', '--out', help='PNG path (default: <pcd>_view.png)')
    ap.add_argument('--max-height', type=float, default=3.0,
                    help='hide points higher than this above the floor (ceilings, trees)')
    ap.add_argument('--max-points', type=int, default=400_000)
    ap.add_argument('--elev', type=float, default=22, help='camera elevation, deg')
    ap.add_argument('--azim', type=float, default=-65, help='camera azimuth, deg')
    ap.add_argument('--dpi', type=int, default=110)
    args = ap.parse_args()

    xyz = read_pcd(args.pcd)
    floor, _ = find_floor(xyz[:, 2])
    h = xyz[:, 2] - floor
    xyz, h = xyz[h < args.max_height], h[h < args.max_height]
    if len(xyz) > args.max_points:                     # plotting is the slow part
        keep = np.random.default_rng(0).choice(len(xyz), args.max_points, replace=False)
        xyz, h = xyz[keep], h[keep]

    traj = os.path.splitext(args.pcd)[0] + '.tum'
    path = np.loadtxt(traj, ndmin=2)[:, 1:4] if os.path.exists(traj) else None

    ground = h < 0.12                                  # drawn grey, it is everywhere
    fig = plt.figure(figsize=(16, 10), facecolor='white')
    gs = fig.add_gridspec(2, 2, height_ratios=[1.15, 1])

    top = fig.add_subplot(gs[0, 0])
    top.scatter(xyz[ground, 0], xyz[ground, 1], s=0.05, c='#d8d8d8')
    top.scatter(xyz[~ground, 0], xyz[~ground, 1], s=0.10, c=h[~ground], cmap='viridis',
                vmin=0, vmax=args.max_height)
    if path is not None:
        top.plot(path[:, 0], path[:, 1], 'r-', lw=1.2, label='where the robot walked')
        top.legend(loc='upper right', fontsize=8)
    top.set_aspect('equal')
    top.set_title(f'from above — grey is floor, colour is height ({len(xyz)} points)')
    top.set_xlabel('x (m)')
    top.set_ylabel('y (m)')
    top.grid(alpha=.3)

    side = fig.add_subplot(gs[0, 1])
    side.scatter(xyz[:, 0], h, s=0.06, c=h, cmap='viridis', vmin=0, vmax=args.max_height)
    side.set_ylim(-0.6, args.max_height)
    side.set_title('from the side — height above the floor')
    side.set_xlabel('x (m)')
    side.set_ylabel('height (m)')
    side.grid(alpha=.3)

    ax = fig.add_subplot(gs[1, :], projection='3d')
    ax.scatter(xyz[ground, 0], xyz[ground, 1], h[ground], s=0.03, c='#dcdcdc', linewidths=0)
    ax.scatter(xyz[~ground, 0], xyz[~ground, 1], h[~ground], s=0.06, c=h[~ground],
               cmap='viridis', vmin=0, vmax=args.max_height, linewidths=0)
    if path is not None:
        ax.plot(path[:, 0], path[:, 1], np.full(len(path), 0.05), 'r-', lw=1.0)
    ax.view_init(elev=args.elev, azim=args.azim)
    # Heights are exaggerated: 80 m of corridor against 3 m of wall is unreadable
    # at true scale.
    # zoom, or matplotlib shrinks a 77 x 40 x 3 m box to a stamp in the middle
    ax.set_box_aspect((np.ptp(xyz[:, 0]), np.ptp(xyz[:, 1]), 8 * args.max_height), zoom=2.1)
    ax.set_zlim(0, args.max_height)
    ax.set_axis_off()
    ax.set_title(f'perspective (elev {args.elev}, azim {args.azim}, height x8)')

    out = args.out or os.path.splitext(args.pcd)[0] + '_view.png'
    fig.tight_layout()
    fig.savefig(out, dpi=args.dpi)
    print(f'{len(xyz)} points, floor at z={floor:+.3f} m -> {out}')


if __name__ == '__main__':
    main()
