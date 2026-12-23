"""Planar scan matching against a point map: x, y and yaw, nothing else.

Used twice: by map_localizer to hold the real robot on a map it made earlier,
and by tools/odom_map.py to close the loop of a mapping walk.

Why planar: the Go2's own odometry is gravity-aligned and good in z, roll and
pitch; what drifts is x, y and heading. Matching only "structure" - points
between knee and head height, i.e. walls, columns, furniture - also keeps the
ground out of it: on the L1 half of every sweep is floor within 0.4 m of the
head, and a floor constrains exactly the three things we are not solving for.
"""

import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree

# base_link <- utlidar_lidar on the real Go2, measured on 2026-09-11 by matching
# /utlidar/cloud against Unitree's /utlidar/cloud_base point for point (residual
# 0.00000 m). The L1 is mounted upside down, tilted 15 deg forward-down.
R_BASE_LIDAR = np.array([[0.52611, -0.81014, 0.25862],
                         [-0.83867, -0.54464, 0.0],
                         [0.14085, -0.21690, -0.96598]])
T_BASE_LIDAR = np.array([0.2822, 0.0, 0.0])

# The robot's own body and legs, as a box in base_link. The L1 on the head sees
# the front legs: on the first real map they left a trail of 1-2-hit "obstacles"
# 12-33 cm above the floor all along the walked path (median clearance 0.11 m),
# and a range cut-off cannot remove them - the legs are 0.3-0.5 m from the
# sensor, as far as the floor it needs to see.
BODY_BOX = ((-0.45, 0.45), (-0.28, 0.28), (-0.50, 0.15))


def outside_body(base_pts):
    """Mask of (N, 3) base_link points that are not the robot itself."""
    (x0, x1), (y0, y1), (z0, z1) = BODY_BOX
    x, y, z = base_pts[:, 0], base_pts[:, 1], base_pts[:, 2]
    return ~((x > x0) & (x < x1) & (y > y0) & (y < y1) & (z > z0) & (z < z1))


def se2(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


def se2_params(m):
    return float(m[0, 2]), float(m[1, 2]), math.atan2(m[1, 0], m[0, 0])


def apply(m, pts):
    """Transform (N, 2) points by a 3x3 SE(2) matrix."""
    return pts @ m[:2, :2].T + m[:2, 2]


def voxel_down(pts, size):
    """One point per voxel (the first one met); works for 2-D or 3-D."""
    if len(pts) == 0:
        return pts
    _, idx = np.unique(np.floor(pts / size).astype(np.int64), axis=0, return_index=True)
    return pts[np.sort(idx)]


class PlanarMap:
    """The structure points of a map, projected to the floor, with a KD-tree
    and a normal per point (the direction across the wall it lies on)."""

    def __init__(self, xyz, floor_z, band=(0.15, 1.5), voxel=0.05, normal_k=10,
                 field_res=0.05, field_sigma=0.10):
        h = xyz[:, 2] - floor_z
        pts = xyz[(h > band[0]) & (h < band[1])][:, :2]
        self.points = voxel_down(pts, voxel)
        self.tree = cKDTree(self.points)
        self.floor_z = floor_z
        self.band = band
        self.normals, self.linearity = self._normals(normal_k)
        self._likelihood_field(field_res, field_sigma)

    def _likelihood_field(self, res, sigma):
        # exp(-d^2 / 2 sigma^2), d = distance to the nearest map point: what a
        # correlative matcher scores a pose by. Padded so a search that leaves
        # the map reads zeros instead of indexing out of bounds.
        pad = 2.0
        self.origin = self.points.min(0) - pad
        size = np.ceil((self.points.max(0) + pad - self.origin) / res).astype(int) + 1
        occ = np.ones((size[1], size[0]), dtype=bool)
        ij = ((self.points - self.origin) / res).astype(int)
        occ[ij[:, 1], ij[:, 0]] = False
        dist = distance_transform_edt(occ) * res
        self.field = np.exp(-0.5 * (dist / sigma) ** 2).astype(np.float32)
        self.res = res

    def score(self, pts):
        """Mean likelihood of (..., N, 2) points; outside the field scores 0."""
        ij = np.floor((pts - self.origin) / self.res).astype(np.int64)
        h, w = self.field.shape
        inside = (ij[..., 0] >= 0) & (ij[..., 0] < w) & (ij[..., 1] >= 0) & (ij[..., 1] < h)
        val = np.where(inside, self.field[np.clip(ij[..., 1], 0, h - 1), np.clip(ij[..., 0], 0, w - 1)], 0.0)
        return val.mean(-1)

    def _normals(self, k):
        # PCA of each point's k nearest neighbours, batched: the smallest
        # eigenvector is the normal; linearity (1 - l_min / l_max) says whether
        # there is a wall there at all or just a blob (a bush, a person).
        k = min(k, len(self.points))
        _, idx = self.tree.query(self.points, k=k)
        q = self.points[idx] - self.points[idx].mean(1, keepdims=True)
        w, v = np.linalg.eigh(np.einsum('nki,nkj->nij', q, q))
        return v[:, :, 0], 1.0 - w[:, 0] / np.maximum(w[:, 1], 1e-12)

    def __len__(self):
        return len(self.points)


def icp(target, source, init, max_dist=(1.0, 0.5, 0.25, 0.15), iters=10, trim=0.9):
    """Align 2-D `source` points to `target` (a PlanarMap), starting from `init`.

    Point-to-line ICP solved by Gauss-Newton: only the distance across the wall
    a point matched is penalised. It is only a polisher. On the real corridor
    neither point-to-point (every point slid along its wall: 10 deg of heading
    error became 4 deg after 32 iterations) nor point-to-line (stuck at 6 deg
    with a 4 cm residual - clutter fits almost anywhere) recovered from 10 deg;
    `correlative` finds the basin, this finishes the last centimetres.

    Within each correspondence radius the worst (1 - trim) of the matches are
    dropped, which keeps a person walking past or a moved door from dragging
    the fit. Returns (3x3 transform, inlier fraction at the final radius, rmse
    in m across the walls).
    """
    m = init.copy()
    if len(source) < 10:
        return m, 0.0, float('inf')
    for radius in max_dist:
        for _ in range(iters):
            moved = apply(m, source)
            d, j = target.tree.query(moved, distance_upper_bound=radius)
            ok = np.isfinite(d)
            ok[ok] &= target.linearity[j[ok]] > 0.3
            if ok.sum() < 10:
                break
            p, q, n = moved[ok], target.points[j[ok]], target.normals[j[ok]]
            r = ((p - q) * n).sum(1)                      # signed distance across the wall
            keep = np.abs(r) <= np.quantile(np.abs(r), trim)
            p, n, r = p[keep], n[keep], r[keep]
            w = target.linearity[j[ok]][keep]
            # d r / d(dx, dy, dtheta) for a small rotation about the origin
            jac = np.stack([n[:, 0], n[:, 1], n[:, 1] * p[:, 0] - n[:, 0] * p[:, 1]], 1)
            a = jac.T @ (jac * w[:, None])
            b = -jac.T @ (w * r)
            try:
                dx, dy, dth = np.linalg.solve(a + 1e-6 * np.eye(3), b)
            except np.linalg.LinAlgError:
                break
            m = se2(dx, dy, dth) @ m
            if math.hypot(dx, dy) < 1e-4 and abs(dth) < 1e-5:
                break
    moved = apply(m, source)
    d, j = target.tree.query(moved, distance_upper_bound=max_dist[-1])
    ok = np.isfinite(d)
    fitness = float(ok.mean())
    if not ok.any():
        return m, 0.0, float('inf')
    across = ((moved[ok] - target.points[j[ok]]) * target.normals[j[ok]]).sum(1)
    return m, fitness, float(np.sqrt(np.mean(across ** 2)))


def correlative(target, source, init, about, search_xy=0.5, search_yaw=math.radians(8),
                 step_xy=0.05, step_yaw=math.radians(0.5), max_points=600):
    """Brute-force the pose around `init` on the likelihood field.

    Every heading in +-search_yaw (about the point `about`, the robot) and every
    shift in +-search_xy is scored; the best one is returned with its score.
    This is what ICP alone could not do on the real corridor: the score has a
    sharp peak at the right pose (0.94-0.99 there, 0.5-0.8 two degrees off),
    but the clutter around it gives ICP local minima 5-10 deg away.
    """
    src = source
    if len(src) > max_points:
        src = src[np.random.default_rng(0).choice(len(src), max_points, replace=False)]
    base = apply(init, src) - about                    # robot-centred, in the map frame
    shifts = np.arange(-search_xy, search_xy + 1e-9, step_xy)
    sx, sy = np.meshgrid(shifts, shifts, indexing='ij')
    sx, sy = sx.ravel(), sy.ravel()
    best = (-1.0, 0.0, 0.0, 0.0)
    for dth in np.arange(-search_yaw, search_yaw + 1e-9, step_yaw):
        c, s = math.cos(dth), math.sin(dth)
        rot = base @ np.array([[c, s], [-s, c]]) + about          # (N, 2)
        cand = rot[None, :, :] + np.stack([sx, sy], 1)[:, None, :]  # (S, N, 2)
        sc = target.score(cand)
        k = int(np.argmax(sc))
        if sc[k] > best[0]:
            best = (float(sc[k]), float(sx[k]), float(sy[k]), float(dth))
    score, dx, dy, dth = best
    # the correction is a rotation about the robot followed by the shift
    corr = se2(about[0] + dx, about[1] + dy, dth) @ se2(-about[0], -about[1], 0.0)
    return corr @ init, score


def match(target, source, init, about, search_xy=0.5, search_yaw=math.radians(12)):
    """Correlative search (coarse, then fine around the winner), then ICP to
    polish the last centimetres. Returns (transform, score, fitness, rmse)."""
    step_xy, step_yaw = max(0.1, search_xy / 8), max(math.radians(1.0), search_yaw / 12)
    m, _ = correlative(target, source, init, about, search_xy, search_yaw, step_xy, step_yaw)
    m, _ = correlative(target, source, m, apply(m @ np.linalg.inv(init), about[None])[0],
                       step_xy, step_yaw, 0.02, math.radians(0.25))
    m_icp, fit, rmse = icp(target, source, m, max_dist=(0.25, 0.15, 0.10))
    # ICP only polishes: a jump bigger than the fine search step means it slid
    # off into clutter, and the correlative answer stands.
    dx, dy, dth = se2_params(m_icp @ np.linalg.inv(m))
    if math.hypot(dx, dy) < 0.1 and abs(dth) < math.radians(1.0):
        m = m_icp
    score = float(target.score(apply(m, source)))
    _, fit, rmse = icp(target, source, m, max_dist=(0.10,), iters=0)
    return m, score, fit, rmse


def global_match(target, source, init, about, search_xy=1.5):
    """Localise without trusting the heading: every heading (2 deg steps) and
    +-search_xy around `about`, then `match` around the best. The heading is
    what a person gets wrong when they put the robot down, and ICP from 180 deg
    off converges to a wrong answer with confidence."""
    m, _ = correlative(target, source, init, about, search_xy, math.pi, 0.1, math.radians(2.0),
                       max_points=300)
    robot = apply(m @ np.linalg.inv(init), about[None])[0]
    return match(target, source, m, robot, 0.3, math.radians(4))
