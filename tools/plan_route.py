#!/usr/bin/env python3
"""Plan a route that walks the whole mapped floor, and save it as a polyline.

Reads the occupancy grid produced by tools/odom_map.py and writes a dense list
of `x y` pairs in the map frame for go2_navigation's tour_driver to follow.

Planning happens on a coarse lattice (default 0.20 m) derived from the 0.05 m
grid: a lattice node exists only where the fine-grid clearance is at least the
robot's half width plus a margin, so every node is somewhere the body actually
fits. Edge cost is distance plus a penalty for hugging walls, which keeps the
route down the middle of a corridor rather than cutting its corners.

Coverage points are the lattice nodes on a wider spacing. They are ordered
nearest-unvisited-first in *geodesic* distance -- Dijkstra over the lattice, not
straight line, or the order would happily jump through a wall -- and the
Dijkstra paths themselves are concatenated, so consecutive route points are
always joined by ground the robot fits through.

    python3 tools/plan_route.py --map ~/go2_maps/lab --start 6.5 1.1 \
                                --out ~/go2_maps/lab_route.txt

The robot's own position only decides where the tour begins, and which
connected component of the floor is toured: anything it cannot reach from where
it stands is dropped.
"""

import argparse
import heapq
import math
import os

import numpy as np
from scipy import ndimage

NEIGHBOURS = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]


def read_grid(prefix):
    """The .pgm/.yaml pair as (image, resolution, origin_x, origin_y)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    img = plt.imread(prefix + '.pgm')
    meta = open(prefix + '.yaml').read()
    res = float(meta.split('resolution:')[1].split('\n')[0])
    ox, oy = [float(v) for v in
              meta.split('origin: [')[1].split(']')[0].split(',')[:2]]
    return img, res, ox, oy


class Lattice:
    """Coarse traversability graph over the fine occupancy grid."""

    def __init__(self, img, res, ox, oy, step, safe, wall_penalty=2.0, comfort=0.9):
        self.res, self.ox, self.oy = res, ox, oy
        self.H, self.W = img.shape
        self.step = step
        self.clear = ndimage.distance_transform_edt(img == 254) * res

        rs = np.arange(0, self.H, step)
        cs = np.arange(0, self.W, step)
        self.cl = self.clear[np.ix_(rs, cs)]
        self.ok = self.cl >= safe
        self.nr, self.nc = self.ok.shape
        self.pitch_m = step * res
        self.wall_penalty = wall_penalty
        self.comfort = comfort

    # -- coordinate plumbing --------------------------------------------------
    def cell(self, x, y):
        return (int(round(self.H - 1 - (y - self.oy) / self.res)),
                int(round((x - self.ox) / self.res)))

    def node_xy(self, u):
        i, j = divmod(u, self.nc)
        return (self.ox + j * self.step * self.res,
                self.oy + (self.H - 1 - i * self.step) * self.res)

    def index(self, i, j):
        return i * self.nc + j

    def nearest_node(self, x, y):
        r, c = self.cell(x, y)
        ii, jj = np.nonzero(self.ok)
        d2 = (ii - r / self.step) ** 2 + (jj - c / self.step) ** 2
        k = int(d2.argmin())
        return self.index(ii[k], jj[k]), math.sqrt(d2.min()) * self.pitch_m

    # -- search ---------------------------------------------------------------
    def dijkstra(self, src, targets=None):
        """Cost and predecessor arrays from src; stops early once targets are in."""
        dist = np.full(self.nr * self.nc, np.inf)
        prev = np.full(self.nr * self.nc, -1, dtype=np.int64)
        dist[src] = 0.0
        pq = [(0.0, src)]
        left = set(targets) if targets is not None else None
        while pq:
            d, u = heapq.heappop(pq)
            if d > dist[u]:
                continue
            if left is not None:
                left.discard(u)
                if not left:
                    break
            i, j = divmod(u, self.nc)
            for di, dj in NEIGHBOURS:
                a, b = i + di, j + dj
                if not (0 <= a < self.nr and 0 <= b < self.nc) or not self.ok[a, b]:
                    continue
                cost = math.hypot(di, dj) * self.pitch_m
                cost += (self.wall_penalty
                         * max(0.0, self.comfort - self.cl[a, b]) * self.pitch_m)
                v = self.index(a, b)
                nd = d + cost
                if nd < dist[v]:
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))
        return dist, prev

    def prune_unreachable(self, src):
        reach, _ = self.dijkstra(src)
        self.ok &= reach.reshape(self.nr, self.nc) < np.inf


def tour(lat, start, spacing):
    """Visit every coverage point, nearest-unvisited-first, keeping the paths."""
    pitch = max(1, int(round(spacing / lat.pitch_m)))
    points = {lat.index(i, j)
              for i in range(0, lat.nr, pitch)
              for j in range(0, lat.nc, pitch)
              if lat.ok[i, j]}
    points.discard(start)

    visited, cells, cur = 1, [], start
    while points:
        dist, prev = lat.dijkstra(cur, points)
        reachable = [t for t in points if dist[t] < np.inf]
        if not reachable:
            break
        nxt = min(reachable, key=lambda t: dist[t])
        leg, u = [], nxt
        while u != cur:
            leg.append(u)
            u = prev[u]
        cells.extend(reversed(leg))
        cur = nxt
        points.discard(nxt)
        visited += 1
    return cells, visited, len(points)


def densify(xy, spacing, lat, smooth=9, min_clear=0.35):
    """Constant-spacing resample, then a light smooth that may not cut corners."""
    seg = np.hypot(*np.diff(xy, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    t = np.arange(0.0, s[-1], spacing)
    out = np.column_stack([np.interp(t, s, xy[:, 0]), np.interp(t, s, xy[:, 1])])

    pad = np.vstack([out[:1].repeat(smooth, 0), out, out[-1:].repeat(smooth, 0)])
    box = np.ones(smooth) / smooth
    sm = np.column_stack([np.convolve(pad[:, i], box, 'same')[smooth:-smooth]
                          for i in (0, 1)])
    # Smoothing pulls the line towards the inside of a bend; keep the smoothed
    # point only where it is still somewhere the robot fits.
    keep = np.array([lat.clear[lat.cell(x, y)] >= min_clear for x, y in sm])
    out[keep] = sm[keep]
    return out, s[-1]


def preview(path, img, lat, route, start, length, visited):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(14, 8))
    ax.imshow(img, cmap='gray', origin='upper',
              extent=[lat.ox, lat.ox + lat.W * lat.res,
                      lat.oy, lat.oy + lat.H * lat.res])
    ax.plot(route[:, 0], route[:, 1], '-', lw=1.6, color='#1e88e5')
    ax.plot(*start, '*', ms=18, color='#43a047')
    ax.set_xlim(route[:, 0].min() - 3, route[:, 0].max() + 3)
    ax.set_ylim(route[:, 1].min() - 3, route[:, 1].max() + 3)
    ax.set_title('tour: %.1f m, %d coverage points' % (length, visited))
    fig.tight_layout()
    fig.savefig(path, dpi=110)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', default=os.path.expanduser('~/go2_maps/lab'),
                    help='prefix of the .pgm/.yaml pair')
    ap.add_argument('--start', nargs=2, type=float, required=True,
                    metavar=('X', 'Y'), help='robot pose in the map frame')
    ap.add_argument('--out', default=None, help='route file (default <map>_route.txt)')
    ap.add_argument('--lattice', type=float, default=0.20, help='planning pitch (m)')
    ap.add_argument('--safe', type=float, default=0.45,
                    help='clearance a lattice node needs (m)')
    ap.add_argument('--coverage', type=float, default=1.6,
                    help='spacing between coverage points (m)')
    ap.add_argument('--spacing', type=float, default=0.15,
                    help='spacing of the output polyline (m)')
    args = ap.parse_args()

    out = args.out or (args.map + '_route.txt')
    img, res, ox, oy = read_grid(args.map)
    step = max(1, int(round(args.lattice / res)))
    lat = Lattice(img, res, ox, oy, step, args.safe)
    print('lattice %dx%d, %d nodes the body fits in' % (lat.nr, lat.nc, lat.ok.sum()))

    start, gap = lat.nearest_node(*args.start)
    print('starting %.2f m from the robot' % gap)
    lat.prune_unreachable(start)
    print('reachable: %d nodes = %.0f m2' % (lat.ok.sum(), lat.ok.sum() * lat.pitch_m ** 2))

    cells, visited, missed = tour(lat, start, args.coverage)
    if missed:
        print('%d coverage points could not be reached and were dropped' % missed)
    xy = np.array([lat.node_xy(u) for u in [start] + cells])
    route, length = densify(xy, args.spacing, lat)

    np.savetxt(out, route, fmt='%.3f')
    print('route: %d points, %.1f m -> %s' % (len(route), length, out))
    png = os.path.splitext(out)[0] + '.png'
    preview(png, img, lat, route, args.start, length, visited)
    print('preview -> %s' % png)


if __name__ == '__main__':
    main()
