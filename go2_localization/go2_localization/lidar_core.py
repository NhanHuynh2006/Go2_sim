#!/usr/bin/env python3
"""LiDAR odometry and 3-D map localisation, the way field robots do it.

Two pieces, no ROS in here so they can be tested offline on recorded walks
(tools/eval) and run unchanged inside the ROS nodes on the Orin:

* **LidarOdometry** -- KISS-ICP (Vizzo et al., RA-L 2023): point-to-point ICP
  of each scan against a local voxel map, with an adaptive correspondence
  threshold and a robust kernel. On the 154 m yard walk of 2026-09-16 its
  heading drifted 0.2 deg/min where the Go2's leg odometry drifted 1.9
  deg/min; its C++ core takes a few milliseconds a scan.

* **MapLocalizer** -- the same registration, but against the *prior* map of the
  site instead of a local one: scan-to-map ICP in 3-D, started from where the
  odometry says the robot is, the standard for localising on a pre-built point
  cloud (DLL, LOL, the NDT/ICP localisers of the SubT teams). Several recent
  scans are stacked, which is what keeps it matched where one sweep sees little
  (the open end of a yard). Every result is checked -- the share of points that
  land on the map, and how far it moved the estimate -- and one that fails is
  not applied. When too many fail in a row it says so (``healthy`` False) and
  the driver stops, instead of walking on a guess.

Poses are 4x4 numpy arrays. ``T_a_b`` maps points from frame b into frame a.
"""

import math
from collections import deque

import numpy as np

try:                                   # present on the robot and in the eval venv
    from kiss_icp.config import load_config
    from kiss_icp.kiss_icp import KissICP
    from kiss_icp.mapping import VoxelHashMap
    from kiss_icp.registration import Registration
    from kiss_icp.voxelization import voxel_down_sample
except ImportError:                    # unit tests of the pure-numpy parts still run
    KissICP = None


def yaw_of(T):
    return math.atan2(T[1, 0], T[0, 0])


def rot_z(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    return T


def orthonormal(T):
    """The nearest proper rigid transform (SVD projection of the rotation)."""
    T = np.array(T, dtype=np.float64, order='C')
    u, _, vt = np.linalg.svd(T[:3, :3])
    r = u @ vt
    if np.linalg.det(r) < 0:
        u[:, -1] *= -1
        r = u @ vt
    T[:3, :3] = r
    T[3] = (0.0, 0.0, 0.0, 1.0)
    return T


def transform(T, pts):
    return pts @ T[:3, :3].T + T[:3, 3]


def pose_delta(A, B):
    """Translation (m) and rotation (deg) between two poses."""
    D = np.linalg.inv(A) @ B
    ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(D[:3, :3]) - 1.0) / 2.0))))
    return float(np.linalg.norm(D[:3, 3])), ang


class LidarOdometry:
    """KISS-ICP with the settings measured best on the Go2's merged cloud."""

    def __init__(self, max_range=30.0, min_range=0.4, voxel=0.6, input_voxel=0.15, threads=3,
                 max_iterations=100):
        if KissICP is None:
            raise ImportError('kiss-icp is not installed: pip3 install --user kiss-icp')
        cfg = load_config(None)
        cfg.data.max_range, cfg.data.min_range, cfg.data.deskew = max_range, min_range, False
        cfg.mapping.voxel_size = voxel
        cfg.registration.max_num_threads = threads
        # bounded: with nothing to register against, the default 500
        # iterations took seconds a scan on the Orin
        cfg.registration.max_num_iterations = max_iterations
        self.icp = KissICP(config=cfg)
        self.input_voxel = input_voxel
        self.frames = 0

    def update(self, points_base):
        """Register one scan (N, 3) in base_link; returns T_odom_base."""
        pts = np.asarray(points_base, np.float64)
        if self.input_voxel:
            pts = voxel_down_sample(pts, self.input_voxel)
        self.icp.register_frame(pts, np.zeros(len(pts)))
        self.frames += 1
        return self.icp.last_pose.copy()


class MapLocalizer:
    """Scan-to-prior-map ICP, gated, with a health flag."""

    def __init__(self, map_points, voxel=0.5, stack=4, source_voxel=0.4, max_corr=0.8,
                 kernel=0.25, inlier_dist=0.3, min_inliers=0.55, init_margin=0.10,
                 max_range=15.0, max_step_m=1.0, max_step_deg=10.0, unhealthy_after=8,
                 min_coverage=0.30, threads=3):
        if KissICP is None:
            raise ImportError('kiss-icp is not installed: pip3 install --user kiss-icp')
        from scipy.spatial import cKDTree
        pts = np.asarray(map_points, np.float64)
        self.map = VoxelHashMap(voxel_size=voxel, max_distance=1e6, max_points_per_voxel=20)
        self.map.add_points(voxel_down_sample(pts, voxel * 0.25))
        self.tree = cKDTree(voxel_down_sample(pts, 0.15))
        self.map_floor = floor_height(pts[:, 2])
        # the map's walls and furniture, for the reverse check in coverage()
        band = pts[(pts[:, 2] > self.map_floor + 0.3) & (pts[:, 2] < self.map_floor + 1.6)]
        self.structure = voxel_down_sample(band, 0.2) if len(band) else band
        self.structure_tree = cKDTree(self.structure[:, :2]) if len(band) else None
        self.min_coverage = min_coverage
        self.reg = Registration(max_num_iterations=30, convergence_criterion=1e-4,
                                max_num_threads=threads)
        self.stack = deque(maxlen=stack)            # (T_odom_base, points in base)
        self.source_voxel = source_voxel
        self.max_corr, self.kernel = max_corr, kernel
        self.inlier_dist, self.min_inliers = inlier_dist, min_inliers
        self.max_step_m, self.max_step_deg = max_step_m, max_step_deg
        self.unhealthy_after = unhealthy_after
        # Only what the map can contain is matched. A survey map holds what
        # was seen within ~15 m of the walked path; the OS1 sees 80 m. With
        # everything in, a scan at its true pose scored 0.35-0.53 on the yard
        # map; cut to 15 m, 0.59-0.84 -- the difference is sky and far trees,
        # not error.
        self.max_range = max_range
        self.init_margin = init_margin
        self.T_map_odom = None
        self.failures = 0
        self.last = {}

    @property
    def healthy(self):
        return self.T_map_odom is not None and self.failures < self.unhealthy_after

    def fitness(self, pts_map):
        d, _ = self.tree.query(pts_map, distance_upper_bound=self.inlier_dist)
        return float(np.isfinite(d).mean()) if len(d) else 0.0

    def coverage(self, T_map_base, src_base, radius=10.0, dist=0.35):
        """Share of the map's structure around the robot that this scan explains.

        Inlier share alone cannot tell a right place from a similar one: a
        corridor scan fits most corridors, and on 2026-09-17 the whole-map
        search placed scans from the yard onto the map of a different building
        at fitness 0.66-0.69. The other direction tells them apart -- at the
        true pose the scan saw 34-63 % of the walls the map has within 10 m;
        wrongly placed, at most 28 %, mostly under 15 %.
        """
        if self.structure_tree is None:
            return 0.0
        from scipy.spatial import cKDTree
        idx = self.structure_tree.query_ball_point(T_map_base[:2, 3], radius)
        if len(idx) < 50:
            return 0.0
        near = self.structure[idx]
        d, _ = cKDTree(transform(T_map_base, src_base)).query(near, distance_upper_bound=dist)
        return float(np.isfinite(d).mean())

    def _source(self, T_odom_base):
        """Recent scans stacked into the current base frame."""
        inv = np.linalg.inv(T_odom_base)
        parts = [transform(inv @ T, p) for T, p in self.stack]
        pts = np.vstack(parts)
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) < self.max_range]
        return voxel_down_sample(np.ascontiguousarray(pts), self.source_voxel)

    def align(self, src_base, guess_map_base, max_corr=None, kernel=None):
        # pybind/Eigen aborts the whole process on a non-contiguous or
        # non-float64 array rather than raising, so make both explicit
        # non-float64 array rather than raising, so make both explicit. Sophus
        # also aborts on a rotation that is not orthonormal to ~1e-10, and one
        # built from the Go2's float32 quaternion is not: project it first.
        src_base = np.ascontiguousarray(src_base, dtype=np.float64)
        guess_map_base = orthonormal(guess_map_base)
        T = self.reg.align_points_to_map(points=src_base, voxel_map=self.map,
                                         initial_guess=guess_map_base,
                                         max_correspondance_distance=max_corr or self.max_corr,
                                         kernel=kernel or self.kernel)
        return T, self.fitness(transform(T, src_base))

    def initialise(self, T_map_base_guess, T_odom_base, xy_window=2.0, yaw_window_deg=30.0,
                   step=1.0, yaw_step_deg=10.0):
        """First fix around a guess: try a small grid of starts, keep the best."""
        src = self._source(T_odom_base) if self.stack else None
        if src is None or len(src) < 50:
            return False
        # Height from the floors, not from the guess: a map's z origin is
        # wherever its survey's odometry started, a metre either way of this
        # session's, and ICP from 0.3 m too high or low starts in the wrong basin.
        T_map_base_guess = np.array(T_map_base_guess, dtype=np.float64)
        scan_floor = floor_height((src @ T_map_base_guess[:3, :3].T)[:, 2])
        T_map_base_guess[2, 3] = self.map_floor - scan_floor
        best = (0.0, None)
        for dyaw in np.radians(np.arange(-yaw_window_deg, yaw_window_deg + 1e-6, yaw_step_deg)):
            for dx in np.arange(-xy_window, xy_window + 1e-6, step):
                for dy in np.arange(-xy_window, xy_window + 1e-6, step):
                    G = T_map_base_guess.copy()
                    G[:2, 3] += (dx, dy)
                    G[:3, :3] = rot_z(dyaw)[:3, :3] @ G[:3, :3]
                    T, fit = self.align(src, G, max_corr=1.5, kernel=0.5)
                    if fit > best[0]:
                        best = (fit, T)
        fit, T = best
        if T is None:
            return False
        T, fit = self.align(src, T)                      # tighten
        cover = self.coverage(T, src)
        need = self.min_inliers + self.init_margin
        good = fit >= need and cover >= self.min_coverage
        self.last = {'fitness': fit, 'coverage': cover,
                     'state': 'initialised' if good else 'init rejected'}
        if not good:
            return False
        self.T_map_odom = T @ np.linalg.inv(T_odom_base)
        self.failures = 0
        return True

    def update(self, points_base, T_odom_base):
        """Add a scan; refine map <- odom. Returns True if the correction was applied."""
        self.stack.append((T_odom_base.copy(), np.asarray(points_base, np.float64)))
        if self.T_map_odom is None:
            return False
        src = self._source(T_odom_base)
        guess = self.T_map_odom @ T_odom_base
        T, fit = self.align(src, guess)
        step_m, step_deg = pose_delta(guess, T)
        ok = fit >= self.min_inliers and step_m <= self.max_step_m and step_deg <= self.max_step_deg
        self.last = {'fitness': fit, 'step_m': step_m, 'step_deg': step_deg,
                     'state': 'tracking' if ok else 'rejected'}
        if not ok:
            self.failures += 1
            return False
        self.failures = 0
        self.T_map_odom = T @ np.linalg.inv(T_odom_base)
        return True

    def pose(self, T_odom_base):
        return None if self.T_map_odom is None else self.T_map_odom @ T_odom_base


def floor_height(z, bin_size=0.02):
    """The most populated horizontal layer in the lower half of a cloud."""
    low = z[z < np.median(z)]
    if low.size == 0:
        return float(np.median(z))
    edges = np.arange(float(low.min()), float(low.max()) + bin_size, bin_size)
    if edges.size < 2:
        return float(low.min())
    hist, edges = np.histogram(low, bins=edges)
    k = int(np.argmax(hist))
    return 0.5 * (edges[k] + edges[k + 1])


def search_whole_map(loc, planar, T_odom, candidates=8, step=1.0, yaw_step_deg=5.0):
    """Localise with no guess at all. True if ``loc`` is now initialised.

    NOT used by the robot, and kept only for evaluation: on the yard walk it
    found the right place from 1 of 4 starts and, on a map of a different
    building, accepted a wrong place once in 4 with every check passed. Long
    corridors look alike; without a prior, geometry alone cannot tell them apart.

    A coarse 2-D sweep first -- the scan's walls and furniture, flattened, scored
    on the map's likelihood field at every standable spot 1 m apart and every
    10 deg -- because 3-D ICP needs a start within a metre or two. Then the best
    few spots get the full 3-D initialisation, whose fitness gate decides.
    """
    src = loc._source(T_odom)
    lv = src @ T_odom[:3, :3].T                       # levelled with the odometry's attitude
    floor = floor_height(lv[:, 2])
    xy = lv[(lv[:, 2] > floor + 0.15) & (lv[:, 2] < floor + 1.5), :2]
    if len(xy) < 50:
        return False
    rng = np.random.default_rng(0)
    xy = xy[rng.choice(len(xy), min(400, len(xy)), replace=False)]
    centre = xy.mean(0)
    xy = xy - centre
    pts = planar.points
    lo, hi = pts.min(0) - 1.0, pts.max(0) + 1.0
    grid = np.stack(np.meshgrid(np.arange(lo[0], hi[0], step), np.arange(lo[1], hi[1], step),
                                indexing='ij'), -1).reshape(-1, 2)
    d, _ = planar.tree.query(grid)
    cand = grid[(d > 0.5) & (d < 8.0)]
    best = []
    for yaw in np.radians(np.arange(0.0, 360.0, yaw_step_deg)):
        c, s = math.cos(yaw), math.sin(yaw)
        turned = xy @ np.array([[c, s], [-s, c]])
        for k in range(0, len(cand), 3000):
            block = cand[k:k + 3000]
            score = planar.score(turned[None, :, :] + block[:, None, :])
            j = int(np.argmax(score))
            best.append((float(score[j]), float(block[j, 0]), float(block[j, 1]), float(yaw)))
    best.sort(reverse=True)
    tried = []
    for score, cx, cy, yaw in best:
        if any(math.hypot(cx - a, cy - b) < 2.0 and abs((yaw - y + math.pi) % (2 * math.pi) - math.pi) < 0.35
               for a, b, y in tried):
            continue
        tried.append((cx, cy, yaw))
        c, s = math.cos(yaw), math.sin(yaw)
        # the scan's centroid lands on (cx, cy); the robot is where that puts its origin,
        # heading the search's rotation on top of its odometry heading
        guess = np.eye(4)
        guess[:3, :3] = rot_z(yaw)[:3, :3] @ T_odom[:3, :3]
        guess[:3, 3] = (cx - (c * centre[0] - s * centre[1]), cy - (s * centre[0] + c * centre[1]),
                        T_odom[2, 3])
        if loc.initialise(orthonormal(guess), T_odom, xy_window=1.0, yaw_window_deg=10.0,
                          step=1.0, yaw_step_deg=10.0):
            return True
        if len(tried) >= candidates:
            break
    return False
