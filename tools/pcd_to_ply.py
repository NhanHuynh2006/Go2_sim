#!/usr/bin/env python3
"""Convert a .pcd map to binary .ply, for viewers that cannot read PCD.

    python3 tools/pcd_to_ply.py ~/go2_maps/lab.pcd      # -> ~/go2_maps/lab.ply
    CloudCompare -O ~/go2_maps/lab.ply

The CloudCompare packaged for this machine has no PCL plugin and refuses .pcd
with "Can't guess file format: unhandled file extension 'pcd'". PLY it reads,
and so do MeshLab, Blender and Open3D.

Points are coloured by height above the floor (the same viridis ramp as
tools/view_map.py), so walls stand out from the ground in the viewer.
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pcd_to_grid import find_floor, read_pcd     # noqa: E402

VIRIDIS = np.array([[68, 1, 84], [72, 40, 120], [62, 74, 137], [49, 104, 142],
                    [38, 130, 142], [31, 158, 137], [53, 183, 121], [109, 205, 89],
                    [180, 222, 44], [253, 231, 37]], dtype=np.uint8)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('pcd')
    ap.add_argument('-o', '--out', help='default: the .pcd path with .ply')
    ap.add_argument('--max-height', type=float, default=3.0,
                    help='height that gets the top colour (and above)')
    args = ap.parse_args()

    xyz = read_pcd(args.pcd)
    floor, _ = find_floor(xyz[:, 2])
    h = np.clip((xyz[:, 2] - floor) / args.max_height, 0, 1)
    rgb = VIRIDIS[(h * (len(VIRIDIS) - 1)).astype(int)]

    out = args.out or os.path.splitext(args.pcd)[0] + '.ply'
    rec = np.empty(len(xyz), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                    ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    rec['x'], rec['y'], rec['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    rec['red'], rec['green'], rec['blue'] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    with open(out, 'wb') as f:
        f.write(('ply\nformat binary_little_endian 1.0\n'
                 f'element vertex {len(xyz)}\n'
                 'property float x\nproperty float y\nproperty float z\n'
                 'property uchar red\nproperty uchar green\nproperty uchar blue\n'
                 'end_header\n').encode())
        f.write(rec.tobytes())
    print(f'{len(xyz)} points, floor at z={floor:+.3f} m -> {out} '
          f'({os.path.getsize(out) / 1e6:.1f} MB)')


if __name__ == '__main__':
    main()
