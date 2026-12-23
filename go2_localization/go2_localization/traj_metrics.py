#!/usr/bin/env python3
"""Trajectory error metrics: ATE, RPE, Frenet lateral error, drift rate.

Pure numpy, no ROS — importable from the analysis CLI and from notebooks.
All functions work on 2D trajectories sampled on a common time base (the CSV
written by traj_logger), with NaN rows meaning "this source had no fresh pose".
"""

import numpy as np


def wrap(a):
    """Wrap angle(s) to [-pi, pi] (either end of the cut for exactly +-pi)."""
    return np.arctan2(np.sin(a), np.cos(a))


def load_csv(path):
    """Read traj.csv into {column_name: np.ndarray}."""
    with open(path) as f:
        header = f.readline().strip().split(',')
    data = np.genfromtxt(path, delimiter=',', skip_header=1, dtype=float)
    if data.ndim == 1:
        data = data.reshape(1, -1)
    return {name: data[:, i] for i, name in enumerate(header)}


def sources(columns):
    """Source labels present in a loaded CSV, in file order."""
    out = []
    for name in columns:
        if name.endswith('_x') and not name.startswith('gt'):
            out.append(name[:-2])
    return out


def valid_mask(cols, label):
    return ~np.isnan(cols[f'{label}_x']) & ~np.isnan(cols[f'{label}_y'])


def path_length(xy):
    if len(xy) < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1)))


def align_se2(gt_xy, est_xy, gt_yaw=None, est_yaw=None):
    """Least-squares SE(2) alignment of est onto gt (Umeyama, no scale).

    Only for sources with no absolute reference (pure leg odometry). GPS-anchored
    estimates must be scored unaligned, otherwise the metric hides the very bias
    the fusion is supposed to remove.
    """
    gt_c = gt_xy - gt_xy.mean(axis=0)
    est_c = est_xy - est_xy.mean(axis=0)
    h = est_c.T @ gt_c
    u, _, vt = np.linalg.svd(h)
    r = vt.T @ u.T
    if np.linalg.det(r) < 0:
        vt[-1, :] *= -1
        r = vt.T @ u.T
    t = gt_xy.mean(axis=0) - (r @ est_xy.mean(axis=0).T).T
    aligned = (r @ est_xy.T).T + t
    dyaw = np.arctan2(r[1, 0], r[0, 0])
    return aligned, (None if est_yaw is None else wrap(est_yaw + dyaw))


def ate(gt_xy, est_xy):
    """Absolute trajectory error statistics (metres)."""
    e = np.linalg.norm(est_xy - gt_xy, axis=1)
    return {
        'rmse': float(np.sqrt(np.mean(e ** 2))),
        'mean': float(np.mean(e)),
        'median': float(np.median(e)),
        'std': float(np.std(e)),
        'min': float(np.min(e)),
        'max': float(np.max(e)),
        'final': float(e[-1]),
        'n': int(len(e)),
    }, e


def yaw_error(gt_yaw, est_yaw):
    e = np.abs(wrap(est_yaw - gt_yaw))
    return {
        'rmse_deg': float(np.degrees(np.sqrt(np.mean(e ** 2)))),
        'mean_deg': float(np.degrees(np.mean(e))),
        'max_deg': float(np.degrees(np.max(e))),
    }, e


def rpe(gt_xy, gt_yaw, est_xy, est_yaw, delta_m):
    """Relative pose error over windows of delta_m travelled ground-truth metres.

    For each start index i, find the first j whose ground-truth arc length exceeds
    delta_m, then compare the relative motion gt(i)->gt(j) with est(i)->est(j) in
    the body frame of the start pose (the standard KITTI/TUM formulation).
    """
    if len(gt_xy) < 2:
        return {'delta_m': delta_m, 'n': 0}
    seg = np.linalg.norm(np.diff(gt_xy, axis=0), axis=1)
    arc = np.concatenate([[0.0], np.cumsum(seg)])

    trans, rot = [], []
    j = 0
    for i in range(len(arc)):
        target = arc[i] + delta_m
        if arc[-1] < target:
            break
        j = max(j, i)
        while arc[j] < target:
            j += 1

        def rel(xy, yaw, a, b):
            c, s = np.cos(-yaw[a]), np.sin(-yaw[a])
            d = xy[b] - xy[a]
            return np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]]), wrap(yaw[b] - yaw[a])

        dg, dgy = rel(gt_xy, gt_yaw, i, j)
        de, dey = rel(est_xy, est_yaw, i, j)
        trans.append(float(np.linalg.norm(de - dg)))
        rot.append(float(abs(wrap(dey - dgy))))

    if not trans:
        return {'delta_m': delta_m, 'n': 0}
    trans = np.asarray(trans)
    rot = np.asarray(rot)
    return {
        'delta_m': delta_m,
        'n': int(len(trans)),
        'trans_rmse': float(np.sqrt(np.mean(trans ** 2))),
        'trans_mean': float(np.mean(trans)),
        'trans_max': float(np.max(trans)),
        'trans_pct': float(100.0 * np.mean(trans) / delta_m),
        'rot_rmse_deg': float(np.degrees(np.sqrt(np.mean(rot ** 2)))),
        'rot_deg_per_m': float(np.degrees(np.mean(rot)) / delta_m),
    }


def frenet_error(gt_xy, est_xy):
    """Signed lateral / longitudinal error of each estimate w.r.t. the GT path.

    The estimate is projected onto the ground-truth polyline; lateral is the
    signed perpendicular offset (left of the path positive), longitudinal is the
    along-path offset between the projection and the time-synchronous GT sample.
    """
    a = gt_xy[:-1]
    b = gt_xy[1:]
    ab = b - a
    len2 = np.sum(ab ** 2, axis=1)
    len2[len2 < 1e-12] = 1e-12
    seg = np.linalg.norm(ab, axis=1)
    arc = np.concatenate([[0.0], np.cumsum(seg)])

    lateral = np.zeros(len(est_xy))
    longitudinal = np.zeros(len(est_xy))
    for k, p in enumerate(est_xy):
        ap = p - a
        t = np.clip(np.sum(ap * ab, axis=1) / len2, 0.0, 1.0)
        proj = a + ab * t[:, None]
        d = np.linalg.norm(proj - p, axis=1)
        i = int(np.argmin(d))
        # Sign: cross product of the segment direction with the offset vector.
        cross = ab[i, 0] * (p[1] - a[i, 1]) - ab[i, 1] * (p[0] - a[i, 0])
        lateral[k] = np.sign(cross) * d[i]
        longitudinal[k] = (arc[i] + t[i] * seg[i]) - arc[min(k, len(arc) - 1)]

    return {
        'lat_rmse': float(np.sqrt(np.mean(lateral ** 2))),
        'lat_mean': float(np.mean(lateral)),
        'lat_abs_mean': float(np.mean(np.abs(lateral))),
        'lat_std': float(np.std(lateral)),
        'lat_max_abs': float(np.max(np.abs(lateral))),
        'lon_rmse': float(np.sqrt(np.mean(longitudinal ** 2))),
        'lon_abs_mean': float(np.mean(np.abs(longitudinal))),
    }, lateral, longitudinal


def evaluate(cols, label, align=False):
    """Full metric set for one source label of a loaded traj.csv."""
    m = valid_mask(cols, label)
    if m.sum() < 10:
        return {'label': label, 'valid_samples': int(m.sum()), 'error': 'not enough data'}

    t = cols['t'][m]
    gt_xy = np.column_stack([cols['gt_x'][m], cols['gt_y'][m]])
    gt_yaw = cols['gt_yaw'][m]
    est_xy = np.column_stack([cols[f'{label}_x'][m], cols[f'{label}_y'][m]])
    est_yaw = cols[f'{label}_yaw'][m]
    if np.isnan(est_yaw).any():
        est_yaw = np.nan_to_num(est_yaw, nan=gt_yaw[0])

    if align:
        est_xy, est_yaw = align_se2(gt_xy, est_xy, gt_yaw, est_yaw)

    ate_stats, ate_series = ate(gt_xy, est_xy)
    yaw_stats, _ = yaw_error(gt_yaw, est_yaw)
    fren, lat_series, _ = frenet_error(gt_xy, est_xy)
    dist = path_length(gt_xy)

    return {
        'label': label,
        'aligned': bool(align),
        'valid_samples': int(m.sum()),
        'coverage_pct': float(100.0 * m.sum() / len(cols['t'])),
        'duration_s': float(t[-1] - t[0]),
        'path_length_m': dist,
        'ate': ate_stats,
        'yaw': yaw_stats,
        'frenet': fren,
        'rpe': {f'{d:g}m': rpe(gt_xy, gt_yaw, est_xy, est_yaw, d) for d in (1.0, 5.0, 10.0)},
        'drift_rate_pct': float(100.0 * ate_stats['final'] / dist) if dist > 1e-6 else float('nan'),
        'series': {'t': t, 'ate': ate_series, 'lateral': lat_series,
                   'gt_xy': gt_xy, 'est_xy': est_xy},
    }
