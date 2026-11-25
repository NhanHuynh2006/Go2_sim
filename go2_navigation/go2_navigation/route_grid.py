#!/usr/bin/env python3
"""The static map as something you can plan a route over.

Shared by tools/plan_route.py, which plans the whole tour offline, and by
go2_navigation's tour_driver, which re-plans a detour around an obstacle that
turns out to be blocking the tour. Both need the same three things: the
occupancy grid as a clearance field, a lattice of places the body fits, and a
shortest path over that lattice that prefers the middle of a corridor.

Keeping them in one module is not just tidiness. A detour planned on different
assumptions from the route it rejoins is a detour that can end somewhere the
follower will not accept.
"""

import heapq
import math

import numpy as np
from scipy import ndimage

NEIGHBOURS = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]

FREE = 254          # the value nav2_map_server writes for known-free cells


def read_pgm(path):
    """A binary PGM as a numpy array. No matplotlib, no PIL.

    This runs on the robot as well as the laptop, and the robot should not need
    an imaging stack to know where the walls are.
    """
    with open(path, 'rb') as fh:
        raw = fh.read()
    if raw[:2] != b'P5':
        raise ValueError('%s: only binary PGM (P5) is supported' % path)
    fields, pos = [], 2
    while len(fields) < 3:
        while pos < len(raw) and raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b'#':
            while pos < len(raw) and raw[pos:pos + 1] not in (b'\n', b'\r'):
                pos += 1
            continue
        start = pos
        while pos < len(raw) and not raw[pos:pos + 1].isspace():
            pos += 1
        fields.append(int(raw[start:pos]))
    width, height, maxval = fields
    pos += 1                                        # the one whitespace after maxval
    dtype = np.uint8 if maxval < 256 else np.dtype('>u2')
    return np.frombuffer(raw, dtype=dtype, count=width * height,
                         offset=pos).reshape(height, width)


def read_meta(path):
    """resolution and origin out of a map .yaml, without a yaml parser."""
    text = open(path).read()
    res = float(text.split('resolution:')[1].split('\n')[0])
    ox, oy = [float(v) for v in
              text.split('origin: [')[1].split(']')[0].split(',')[:2]]
    return res, ox, oy


class ClearanceMap:
    """Distance from every cell to the nearest cell that is not known-free."""

    def __init__(self, prefix):
        self.image = read_pgm(prefix + '.pgm')
        self.res, self.ox, self.oy = read_meta(prefix + '.yaml')
        self.H, self.W = self.image.shape
        self.clear = ndimage.distance_transform_edt(self.image == FREE) * self.res

    def cell(self, x, y):
        return (int(round(self.H - 1 - (y - self.oy) / self.res)),
                int(round((x - self.ox) / self.res)))

    def xy(self, row, col):
        return self.ox + col * self.res, self.oy + (self.H - 1 - row) * self.res

    def at(self, x, y):
        r, c = self.cell(x, y)
        if 0 <= r < self.H and 0 <= c < self.W:
            return float(self.clear[r, c])
        return 0.0

    def room(self, x, y, heading, need, limit=2.0, step=0.4):
        """How far along `heading` the map stays clear by at least `need`."""
        d = step
        while d <= limit:
            if self.at(x + d * math.cos(heading), y + d * math.sin(heading)) < need:
                return d - step
            d += step
        return limit


class Lattice:
    """Coarse traversability graph over a ClearanceMap.

    A node exists only where the body fits with `safe` metres to spare, and an
    edge costs its length plus a penalty for passing closer than `comfort` to
    something. That penalty is what keeps a planned path down the centre of a
    corridor instead of shaving its corners.
    """

    def __init__(self, cmap, step=4, safe=0.45, wall_penalty=2.0, comfort=0.9):
        self.map = cmap
        self.step = step
        self.pitch = step * cmap.res
        self.wall_penalty = wall_penalty
        self.comfort = comfort
        rows = np.arange(0, cmap.H, step)
        cols = np.arange(0, cmap.W, step)
        self.clear = cmap.clear[np.ix_(rows, cols)]
        self.ok = self.clear >= safe
        self.base_ok = self.ok.copy()
        self.nr, self.nc = self.ok.shape

    # -- addressing -----------------------------------------------------------
    def index(self, i, j):
        return i * self.nc + j

    def rowcol(self, node):
        return divmod(node, self.nc)

    def node_xy(self, node):
        i, j = self.rowcol(node)
        return self.map.xy(i * self.step, j * self.step)

    def nearest(self, x, y):
        """The reachable lattice node closest to a point, and how far away."""
        r, c = self.map.cell(x, y)
        ii, jj = np.nonzero(self.ok)
        if len(ii) == 0:
            return None, float('inf')
        d2 = (ii - r / self.step) ** 2 + (jj - c / self.step) ** 2
        k = int(d2.argmin())
        return self.index(ii[k], jj[k]), math.sqrt(d2.min()) * self.pitch

    # -- temporary obstacles --------------------------------------------------
    def block(self, points, radius):
        """Close every node within `radius` of any of these map-frame points.

        Used to plan around something that is not in the map: a person, a bin,
        a door that is shut today. Call restore() to forget them again.
        """
        self.ok = self.base_ok.copy()
        if len(points) == 0:
            return
        span = max(1, int(math.ceil(radius / self.pitch)))
        for x, y in points:
            r, c = self.map.cell(x, y)
            i, j = r // self.step, c // self.step
            lo_i, hi_i = max(0, i - span), min(self.nr, i + span + 1)
            lo_j, hi_j = max(0, j - span), min(self.nc, j + span + 1)
            self.ok[lo_i:hi_i, lo_j:hi_j] = False

    def restore(self):
        self.ok = self.base_ok.copy()

    # -- search ---------------------------------------------------------------
    def dijkstra(self, src, targets=None):
        dist = np.full(self.nr * self.nc, np.inf)
        prev = np.full(self.nr * self.nc, -1, dtype=np.int64)
        dist[src] = 0.0
        queue = [(0.0, src)]
        left = set(targets) if targets is not None else None
        while queue:
            d, u = heapq.heappop(queue)
            if d > dist[u]:
                continue
            if left is not None:
                left.discard(u)
                if not left:
                    break
            i, j = self.rowcol(u)
            for di, dj in NEIGHBOURS:
                a, b = i + di, j + dj
                if not (0 <= a < self.nr and 0 <= b < self.nc) or not self.ok[a, b]:
                    continue
                cost = math.hypot(di, dj) * self.pitch
                cost += (self.wall_penalty
                         * max(0.0, self.comfort - self.clear[a, b]) * self.pitch)
                v = self.index(a, b)
                if d + cost < dist[v]:
                    dist[v] = d + cost
                    prev[v] = u
                    heapq.heappush(queue, (d + cost, v))
        return dist, prev

    def astar(self, src, dst):
        """Shortest path to one node, guided by the straight-line distance.

        Dijkstra is the right tool when many goals have to be compared at once
        -- the coverage tour needs the distance to every unvisited point before
        it can pick the nearest. For a single goal, which is what a detour
        round an obstacle is, the heuristic saves most of the expansion: Nav2
        makes the same split between its NavFn and Smac 2D planners.
        """
        goal_i, goal_j = self.rowcol(dst)

        def heuristic(node):
            i, j = self.rowcol(node)
            return math.hypot(i - goal_i, j - goal_j) * self.pitch

        dist = {src: 0.0}
        prev = {}
        queue = [(heuristic(src), 0.0, src)]
        seen = set()
        while queue:
            _, d, u = heapq.heappop(queue)
            if u in seen:
                continue
            seen.add(u)
            if u == dst:
                break
            i, j = self.rowcol(u)
            for di, dj in NEIGHBOURS:
                a, b = i + di, j + dj
                if not (0 <= a < self.nr and 0 <= b < self.nc) or not self.ok[a, b]:
                    continue
                cost = math.hypot(di, dj) * self.pitch
                cost += (self.wall_penalty
                         * max(0.0, self.comfort - self.clear[a, b]) * self.pitch)
                v = self.index(a, b)
                nd = d + cost
                if nd < dist.get(v, float('inf')):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(queue, (nd + heuristic(v), nd, v))
        if dst not in seen:
            return None
        nodes, u = [dst], dst
        while u != src:
            u = prev[u]
            nodes.append(u)
        nodes.reverse()
        return nodes

    def path(self, start_xy, goal_xy):
        """A polyline of map-frame points, or None if there is no way through."""
        src, _ = self.nearest(*start_xy)
        dst, _ = self.nearest(*goal_xy)
        if src is None or dst is None:
            return None
        nodes = self.astar(src, dst)
        if nodes is None:
            return None
        return np.array([self.node_xy(u) for u in nodes])


def resample(xy, spacing):
    """A polyline at constant spacing, so a follower's arithmetic is uniform."""
    if len(xy) < 2:
        return xy
    seg = np.hypot(*np.diff(xy, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] < spacing:
        return xy
    t = np.arange(0.0, s[-1], spacing)
    return np.column_stack([np.interp(t, s, xy[:, 0]), np.interp(t, s, xy[:, 1])])
