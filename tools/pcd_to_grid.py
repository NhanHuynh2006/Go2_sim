#!/usr/bin/env python3
"""Turn a 3D point-cloud map (FAST-LIO's .pcd) into a 2D map Nav2 can load.

    ./tools/pcd_to_grid.py ~/go2_maps/lab.pcd -o ~/go2_maps/lab     # -> lab.pgm + lab.yaml

The robot only cares about what it can bump into, so the grid is a slice:

* the floor is found, not assumed - the histogram of z has one tall peak near
  the bottom, and FAST-LIO's map frame is wherever the IMU was at start-up, so
  "z = 0" is the sensor, not the ground;
* a cell is occupied when a point sits between `--min-height` and `--max-height`
  above that floor (defaults: 0.10 m, clear of floor noise, to 0.60 m, just
  over the Go2's standing height);
* a cell is free when the floor was seen there and nothing stands on it, or
  when a ray cast from the walked path (the .tum next to the .pcd) crossed it
  before reaching an obstacle - see ray_free for why the floor alone is not
  enough on the Go2;
* everything else is unknown, and Nav2 decides whether to cross unknown space.

Reads binary and ASCII PCD with any field layout (no Open3D or PCL needed).
"""

import argparse
import os
import sys

import numpy as np
from scipy.ndimage import binary_dilation

PCD_TYPES = {('F', 4): 'f4', ('F', 8): 'f8', ('I', 1): 'i1', ('I', 2): 'i2',
             ('I', 4): 'i4', ('U', 1): 'u1', ('U', 2): 'u2', ('U', 4): 'u4'}


def read_pcd(path):
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline().decode('ascii', 'replace').strip()
            if not line or line.startswith('#'):
                continue
            key, *vals = line.split()
            header[key.upper()] = vals
            if key.upper() == 'DATA':
                break
        body = f.read()
    names = header['FIELDS']
    sizes = [int(s) for s in header['SIZE']]
    types = header['TYPE']
    counts = [int(c) for c in header.get('COUNT', ['1'] * len(names))]
    n = int(header['POINTS'][0])
    fmt = header['DATA'][0]
    dtype = np.dtype([(nm if nm != '_' else f'_pad{i}', PCD_TYPES[(t, s)], (c,) if c > 1 else ())
                      for i, (nm, s, t, c) in enumerate(zip(names, sizes, types, counts))])
    if fmt == 'binary':
        pts = np.frombuffer(body, dtype=dtype, count=n)
    elif fmt == 'ascii':
        pts = np.loadtxt(body.decode().splitlines(), dtype=dtype, max_rows=n)
    else:
        sys.exit(f'{path}: PCD encoding "{fmt}" not supported (save as binary or ascii)')
    xyz = np.stack([pts['x'], pts['y'], pts['z']], axis=1).astype(np.float64)
    return xyz[np.isfinite(xyz).all(axis=1)]


def find_floor(z, bin_size=0.02):
    """Height of the lowest dominant horizontal layer."""
    lo, hi = np.percentile(z, [0.5, 99.5])
    hist, edges = np.histogram(z, bins=np.arange(lo, hi + bin_size, bin_size))
    # The floor is the tallest peak in the bottom third of the height range:
    # a ceiling can hold more points than the floor, but it is never below it.
    bottom = max(1, len(hist) // 3)
    k = int(np.argmax(hist[:bottom]))
    return 0.5 * (edges[k] + edges[k + 1]), hist[k] / len(z)


def ray_free(occupied, path_xy, x0, y0, res, max_range=6.0, spacing=0.25, n_rays=720):
    """Cells seen to be empty: rays from every `spacing` metres of the walk,
    in `n_rays` directions, up to the first occupied cell or `max_range`.

    "The floor was seen here" is not enough with the Go2's L1: it sees the
    floor within about a metre of the head, and on the first real map the free
    cells along the walked path had a median clearance of 0.11 m to the next
    unknown or occupied cell - a 0.4 m robot fitted nowhere and NavFn failed to
    plan between two points on the same corridor. A ray that reached a wall
    proves everything before the wall is empty.
    """
    hgt, w = occupied.shape
    free = np.zeros_like(occupied)
    step = np.linalg.norm(np.diff(path_xy, axis=0), axis=1)
    along = np.r_[0.0, np.cumsum(step)]
    keep = np.searchsorted(along, np.arange(0.0, along[-1] + 1e-9, spacing))
    poses = path_xy[np.unique(np.clip(keep, 0, len(path_xy) - 1))]
    ang = np.linspace(0, 2 * np.pi, n_rays, endpoint=False)
    dist = np.arange(0.0, max_range, res / 2)
    dx, dy = np.cos(ang)[:, None] * dist, np.sin(ang)[:, None] * dist     # (rays, steps)
    for px_, py_ in poses:
        cx = ((px_ + dx - x0) / res).astype(int)
        cy = ((py_ + dy - y0) / res).astype(int)
        inside = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < hgt)
        cxc, cyc = np.clip(cx, 0, w - 1), np.clip(cy, 0, hgt - 1)
        hit = occupied[cyc, cxc] | ~inside
        # everything before the first hit along each ray is free
        before = np.cumsum(hit, axis=1) == 0
        free[cyc[before], cxc[before]] = True
    return free


def write_grid(out, img, x0, y0, res):
    """<out>.pgm + <out>.yaml for map_server from a (rows = y up) uint8 grid in
    the map_server convention: 0 occupied, 254 free, 205 unknown."""
    hgt, w = img.shape
    with open(out + '.pgm', 'wb') as f:
        f.write(f'P5\n{w} {hgt}\n255\n'.encode())
        f.write(np.flipud(img).tobytes())   # image rows go down, map y goes up
    with open(out + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(out)}.pgm\n'
                f'mode: trinary\nresolution: {res}\n'
                f'origin: [{x0:.3f}, {y0:.3f}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    n_occ, n_free = int((img == 0).sum()), int((img == 254).sum())
    print(f'{w}x{hgt} cells at {res} m ({w * res:.1f} x {hgt * res:.1f} m): '
          f'{n_occ} occupied, {n_free} free -> {out}.pgm / .yaml')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('pcd')
    ap.add_argument('-o', '--out', help='output path without extension (default: next to the pcd)')
    ap.add_argument('--resolution', type=float, default=0.05, help='m per cell')
    ap.add_argument('--min-height', type=float, default=0.10, help='m above floor')
    ap.add_argument('--max-height', type=float, default=0.60, help='m above floor')
    ap.add_argument('--floor-band', type=float, default=0.05,
                    help='points within this of the floor count as seen floor')
    ap.add_argument('--min-hits', type=int, default=2,
                    help='points a cell needs before it counts as an obstacle')
    ap.add_argument('--traj', help='TUM trajectory of the walk, for ray casting '
                                   '(default: <pcd without .pcd>.tum when it exists)')
    ap.add_argument('--ray-range', type=float, default=6.0,
                    help='how far a ray from the walked path counts as seen, m')
    ap.add_argument('--ray-step', type=float, default=0.25,
                    help='cast rays from every this many metres of the walk')
    ap.add_argument('--max-cells', type=int, default=50_000_000,
                    help='refuse larger grids (50 M cells = ~350 x 350 m at 0.05 m)')
    args = ap.parse_args()

    xyz = read_pcd(args.pcd)
    if len(xyz) == 0:
        sys.exit('no points in the map')
    floor, share = find_floor(xyz[:, 2])
    h = xyz[:, 2] - floor
    print(f'{len(xyz)} points, floor at z={floor:+.3f} m ({100 * share:.0f} % of points in that layer)')

    res = args.resolution
    pad = 10 * res
    # origin on a multiple of the resolution, or the costmap warns of aliasing
    x0, y0 = [np.floor((v - pad) / res) * res for v in xyz[:, :2].min(0)]
    w = int(np.ceil((xyz[:, 0].max() + pad - x0) / res))
    hgt = int(np.ceil((xyz[:, 1].max() + pad - y0) / res))
    # A diverged odometry spreads the map over kilometres; say so instead of
    # asking numpy for a 296 GiB grid (what the first real FAST-LIO run did).
    if w * hgt > args.max_cells:
        sys.exit(f'the map spans {w * res:.0f} x {hgt * res:.0f} m - far larger than anything '
                 'walked; the odometry that built it diverged (check the .tum trajectory)')
    ix = ((xyz[:, 0] - x0) / res).astype(int)
    iy = ((xyz[:, 1] - y0) / res).astype(int)

    obstacle = np.zeros((hgt, w), dtype=np.int32)
    body = (h > args.min_height) & (h < args.max_height)
    np.add.at(obstacle, (iy[body], ix[body]), 1)
    floor_seen = np.zeros((hgt, w), dtype=bool)
    on_floor = np.abs(h) < args.floor_band
    floor_seen[iy[on_floor], ix[on_floor]] = True
    occupied = obstacle >= args.min_hits

    free = floor_seen
    traj = args.traj or os.path.splitext(args.pcd)[0] + '.tum'
    if os.path.exists(traj):
        # Rays stop at walls grown by one cell: the map's walls are points with
        # 5-10 cm gaps between them, and a ray slipping through one would
        # declare the far side of a solid wall free.
        walls = binary_dilation(occupied, iterations=1)
        rays = ray_free(walls, np.loadtxt(traj, ndmin=2)[:, 1:3], x0, y0, res,
                        args.ray_range, args.ray_step)
        print(f'free space: {int(floor_seen.sum())} cells where the floor was seen, '
              f'{int((rays & ~floor_seen).sum())} more by casting rays from {traj}')
        free = floor_seen | rays

    # map_server convention: 0 = occupied (black), 254 = free, 205 = unknown.
    img = np.full((hgt, w), 205, dtype=np.uint8)
    img[free] = 254
    img[occupied] = 0
    write_grid(args.out or os.path.splitext(args.pcd)[0], img, x0, y0, res)


if __name__ == '__main__':
    main()
