#!/usr/bin/env python3
"""Where a second LiDAR sits on the robot, found from what it sees.

The Go2's own L1 is already calibrated to base_link (scan_match.R_BASE_LIDAR).
Any other LiDAR bolted on -- the Ouster OS1 -- sees the same room, so its mount
is the transform that makes its cloud land on the L1's. No tape measure, and it
does not matter which way round the bracket was fitted.

Three stages, each fixing what the previous one cannot:

1. **Floor.** Both sensors see the floor. Rotating the new sensor's floor normal
   onto the L1's floor normal fixes its roll and pitch; the two plane offsets fix
   its height. Yaw and the in-floor position are invisible to a flat floor.
2. **Walls, every heading.** Project both clouds' wall-height points to the
   floor and search all headings and a window of shifts on the L1's likelihood
   field (scan_match.global_match). This is what survives a sensor mounted
   backwards; ICP started from a wrong heading converges confidently to a wrong
   answer.
3. **3-D point-to-plane ICP** from there, all six degrees of freedom at once, to
   take the last centimetres and the small roll/pitch the floor fit leaves.

Pure numpy/scipy, so tests run on the laptop with no sensor attached.
"""

import math

import numpy as np
from scipy.spatial import cKDTree

from go2_perception import camera_geometry as cg


def rotation_between(a, b):
    """Smallest rotation taking unit vector a onto unit vector b."""
    a = np.asarray(a, float) / np.linalg.norm(a)
    b = np.asarray(b, float) / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    if np.linalg.norm(v) < 1e-9:
        if c > 0:
            return np.eye(3)
        # opposite: rotate pi about any axis perpendicular to a
        axis = np.cross(a, [1.0, 0.0, 0.0])
        if np.linalg.norm(axis) < 1e-6:
            axis = np.cross(a, [0.0, 1.0, 0.0])
        axis /= np.linalg.norm(axis)
        return 2.0 * np.outer(axis, axis) - np.eye(3)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * (1.0 / (1.0 + c))


def rot_z(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def floor_plane(points, below=0.0, rng=None):
    """Unit normal pointing up and offset (n . p = d) of the floor under a sensor.

    `below` keeps only points lower than this z (the floor is below the sensor);
    the normal's sign is chosen so that "up" has a positive z component.
    """
    low = points[points[:, 2] < below]
    fit = cg.fit_plane(low, iterations=300, tolerance=0.02, rng=rng)
    if fit is None:
        return None
    n, d, mask = fit
    if n[2] < 0:
        n, d = -n, -d
    return n, d, float(mask.sum()) / max(1, len(low))


def normals(points, k=12):
    """PCA normal and planarity per point."""
    tree = cKDTree(points)
    _, idx = tree.query(points, k=min(k, len(points)))
    nb = points[idx]
    centred = nb - nb.mean(axis=1, keepdims=True)
    cov = np.einsum('nki,nkj->nij', centred, centred) / idx.shape[1]
    w, v = np.linalg.eigh(cov)
    n = v[:, :, 0]
    planarity = 1.0 - w[:, 0] / np.maximum(w[:, 1], 1e-12)
    return n, planarity, tree


def icp_point_to_plane(target, source, r, t, max_dist=(0.5, 0.25, 0.12, 0.08),
                       iterations=12, trim=0.8):
    """Refine source -> target (R, t) in 6 DoF. Returns R, t, inlier share, rmse."""
    tn, planar, tree = normals(target)
    good = planar > 0.6
    r, t = r.copy(), t.copy()
    share, rmse = 0.0, float('nan')
    for radius in max_dist:
        for _ in range(iterations):
            moved = source @ r.T + t
            dist, idx = tree.query(moved, distance_upper_bound=radius)
            ok = np.isfinite(dist) & (idx < len(target))
            ok[ok] &= good[idx[ok]]
            if ok.sum() < 50:
                break
            p, q, n = moved[ok], target[idx[ok]], tn[idx[ok]]
            res = np.einsum('ij,ij->i', p - q, n)
            keep = np.abs(res) <= np.quantile(np.abs(res), trim)
            p, n, res = p[keep], n[keep], res[keep]
            a = np.hstack([np.cross(p, n), n])          # small-angle Jacobian
            x, *_ = np.linalg.lstsq(a, -res, rcond=None)
            w = x[:3]
            dr = cg.rpy_matrix(w[0], w[1], w[2])
            r = dr @ r
            t = dr @ t + x[3:]
            share = float(ok.mean())
            rmse = float(np.sqrt(np.mean(res ** 2)))
            if np.linalg.norm(x) < 1e-5:
                break
    return r, t, share, rmse


def overlap_score(target, moved, cover=0.5, close=0.06):
    """Among target points the moved source also covers, the share it lies on.

    The plain ICP inlier share is meaningless between sensors with different
    fields of view: the OS1 sees 360 degrees to 10 m, the L1 a cone in front, so
    most OS1 points have no L1 partner however good the fit. This asks only
    about the region both saw.
    """
    tree = cKDTree(moved)
    d, _ = tree.query(target, distance_upper_bound=cover)
    covered = np.isfinite(d)
    if covered.sum() < 100:
        return 0.0, 0.0
    return float((d[covered] < close).mean()), float(covered.mean())


def calibrate(target_base, source_sensor, band=(0.2, 1.6), yaw_step_deg=10.0,
              bounds=((-0.6, 0.6), (-0.4, 0.4), (-0.1, 0.6))):
    """base_link <- sensor for a LiDAR whose cloud is `source_sensor`.

    `target_base`: (N, 3) points of an already-calibrated LiDAR, in base_link,
    body already removed. `source_sensor`: (M, 3) points of the new LiDAR in its
    own frame, housing and robot body removed by range. `bounds` is where on the
    robot the sensor can physically be (base_link, m). Returns (R, t, report).

    Stage 2 tries every heading, not just the best wall match: in a cluttered
    room the 2-D wall match picked a wrong basin (a sensor 64 cm ahead of the
    base at body height) with fitness 0.54. Each heading gets its own ICP and is
    judged on overlap in the region both sensors saw.
    """
    from go2_localization.scan_match import PlanarMap, global_match, se2_params

    tgt_floor = floor_plane(target_base, below=target_base[:, 2].min() + 0.6)
    src_floor = floor_plane(source_sensor, below=0.0)
    if tgt_floor is None or src_floor is None:
        raise RuntimeError('no floor visible to one of the sensors')
    n_t, d_t, share_t = tgt_floor
    n_s, d_s, share_s = src_floor

    # Stage 1: floor.  R0 n_s = n_t ; n_t . (R0 p + t0) = d_t for floor points.
    r0 = rotation_between(n_s, n_t)
    t0 = n_t * (d_t - d_s)

    coarse_t = cg.voxel_down(target_base, 0.06)
    coarse_s = cg.voxel_down(source_sensor, 0.06)
    fine_t = cg.voxel_down(target_base, 0.03)
    fine_s = cg.voxel_down(source_sensor, 0.03)

    def inside(t):
        return all(lo <= v <= hi for v, (lo, hi) in zip(t, bounds))

    candidates = []
    # the 2-D wall match's answer is one hypothesis among the headings
    try:
        floor_z = d_t / n_t[2]
        staged = source_sensor @ r0.T + t0
        h = staged[:, 2] - floor_z
        walls = staged[(h > band[0]) & (h < band[1])][:, :2]
        target_map = PlanarMap(target_base, floor_z, band=band)
        if len(walls) > 100 and len(target_map) > 100:
            m, _, _, _ = global_match(target_map, walls, np.eye(3), np.zeros(2), search_xy=0.6)
            dx, dy, yaw = se2_params(m)
            candidates.append((yaw, np.array([dx, dy, 0.0])))
    except Exception:                                          # noqa: BLE001
        pass
    for yaw in np.radians(np.arange(0.0, 360.0, yaw_step_deg)):
        candidates.append((float(yaw), np.zeros(3)))

    scored = []
    for yaw, shift in candidates:
        rz = rot_z(yaw)
        r1, t1 = rz @ r0, rz @ t0 + shift
        r, t, _, rmse = icp_point_to_plane(coarse_t, coarse_s, r1, t1,
                                           max_dist=(0.6, 0.3, 0.15), iterations=8)
        if not inside(t):
            continue
        fit, cover = overlap_score(coarse_t, coarse_s @ r.T + t, close=0.10)
        scored.append((fit, cover, rmse, r, t))
    if not scored:
        raise RuntimeError('no heading gave a mount inside the robot bounds %s' % (bounds,))
    scored.sort(key=lambda q: (-q[0], q[2]))
    best_fit, best_cover, _, r, t = scored[0]
    # Many headings converge to the same answer; the runner-up that matters is
    # the best *different* mount. A close second there means the room is
    # ambiguous (a symmetric corridor) and the result should not be trusted.
    yaw_best = math.atan2(r[1, 0], r[0, 0])
    runner_up = 0.0
    for fit, _, _, r2, t2 in scored[1:]:
        dyaw = abs((math.atan2(r2[1, 0], r2[0, 0]) - yaw_best + math.pi) % (2 * math.pi) - math.pi)
        if dyaw > math.radians(10) or np.linalg.norm(t2 - t) > 0.15:
            runner_up = fit
            break

    # Stage 3: fine 6-DoF refinement from the winner.
    r, t, share, rmse = icp_point_to_plane(fine_t, fine_s, r, t,
                                           max_dist=(0.15, 0.08, 0.05))
    # 10 cm, not less: the OS1-32's rings are ~15 cm apart at 3 m, so an L1 point
    # between two rings is that far from the nearest OS1 point on a perfect fit.
    overlap, cover = overlap_score(fine_t, fine_s @ r.T + t, close=0.10)
    roll, pitch, yaw_final = cg.matrix_rpy(r)
    report = {'floor_inliers': (round(share_t, 2), round(share_s, 2)),
              'headings_tried': len(candidates), 'headings_in_bounds': len(scored),
              'coarse_best': round(best_fit, 3), 'coarse_runner_up': round(runner_up, 3),
              'overlap': round(overlap, 3), 'covered': round(cover, 3),
              'icp_inliers': round(share, 3), 'icp_rmse_cm': round(100 * rmse, 2),
              'x': float(t[0]), 'y': float(t[1]), 'z': float(t[2]),
              'roll': roll, 'pitch': pitch, 'yaw': yaw_final}
    return r, t, report
