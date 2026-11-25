#!/usr/bin/env python3
"""A map from one recorded walk, with the drift taken out by the LiDAR itself.

    python3 tools/slam_map.py ~/go2_maps/lab2_20260915_175037 -o ~/go2_maps/lab2 \\
        --cloud-topic /go2/lidar/merged --odom-topic /go2/odom --cloud-in-base --blind 0

Same outputs as odom_map.py (.pcd, .tum, .pgm/.yaml) and the same placement,
but with the odometry corrected first. Why: the first walk with both LiDARs
(2026-09-15, a 51 x 18 m corridor loop, 125 m) came back 3.5 m from where it
started, and the heading drift left the corridor's walls doubled and the
rectangle skewed. The Go2's leg odometry is good over a few metres and poor in
heading over a hundred; the OS1 sees corridor walls 10 m away. So:

1. **Keyframes** every 0.3 m or 3 deg of odometry.
2. **Scan to submap**: each keyframe's structure points (knee to head height,
   levelled with the odometry's roll and pitch) are matched on the plane against
   the last 25 keyframes, starting from the odometry's prediction
   (scan_match.match: correlative search, then point-to-line ICP).
   In a straight corridor the walls say nothing about the position along it:
   the correction along a direction no matched wall constrains is dropped and
   the odometry's value kept.
3. **Loop closure**: a keyframe that comes back within 4 m of one from more
   than 40 s earlier is matched against those old keyframes with a wide search
   (1.5 m, 10 deg). Accepted only with a high score.
4. **Pose graph** over the keyframes (scipy least squares): sequential
   scan-match edges plus loop edges. The first keyframe is held fixed.
5. The correction (map <- odom) is interpolated between keyframes and applied
   to every odometry sample, and odom_map.build places the sweeps with that.
"""
import math
import os
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import odom_map                                                  # noqa: E402
from odom_map import interp_pose, quat_to_rot, read_bag          # noqa: E402

try:
    from go2_localization import scan_match as sm
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    '..', 'go2_localization'))
    from go2_localization import scan_match as sm
from pcd_to_grid import find_floor                               # noqa: E402

KEY_DIST, KEY_YAW = 0.3, math.radians(3.0)
SUBMAP = 25
LOOP_GAP_S, LOOP_RADIUS = 40.0, 4.0


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def level_rot(q):
    """Rotation that removes yaw and keeps roll and pitch of body quaternion q."""
    r = quat_to_rot(np.asarray(q)[None])[0]
    yaw = math.atan2(r[1, 0], r[0, 0])
    c, s = math.cos(-yaw), math.sin(-yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ r


def structure(xyz_base, q, floor_z, band, max_range):
    lv = xyz_base @ level_rot(q).T
    h = lv[:, 2] - floor_z
    keep = (h > band[0]) & (h < band[1]) & (np.linalg.norm(lv[:, :2], axis=1) < max_range)
    return sm.voxel_down(lv[keep], 0.05)


def constrained(target, source_map_pts, radius=0.15):
    """Unit vectors of the plane directions the matched walls constrain."""
    d, j = target.tree.query(source_map_pts, distance_upper_bound=radius)
    ok = np.isfinite(d)
    ok[ok] &= target.linearity[j[ok]] > 0.3
    if ok.sum() < 30:
        return np.zeros((2, 2)), np.zeros(2)
    n = target.normals[j[ok]]
    w, v = np.linalg.eigh(n.T @ n / ok.sum())
    return v, w / max(w[1], 1e-9)


def submap(poses, clouds_lv, idx):
    pts = [np.column_stack([sm.apply(sm.se2(*poses[i]), clouds_lv[i][:, :2]),
                            clouds_lv[i][:, 2]]) for i in idx]
    return np.vstack(pts)


def rel(a, b):
    """b expressed in a's frame, (x, y, yaw)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])


def optimise(init, edges):
    n = len(init)

    def residuals(x):
        p = x.reshape(n, 3)
        out = [(p[0] - init[0]) * 1e3]
        for i, j, meas, w in edges:
            r = rel(p[i], p[j]) - meas
            r[2] = wrap(r[2])
            out.append(r * w)
        return np.concatenate(out)

    sparsity = lil_matrix((3 + 3 * len(edges), 3 * n), dtype=int)
    sparsity[0:3, 0:3] = 1
    for k, (i, j, _, _) in enumerate(edges):
        row = 3 + 3 * k
        sparsity[row:row + 3, 3 * i:3 * i + 3] = 1
        sparsity[row:row + 3, 3 * j:3 * j + 3] = 1
    sol = least_squares(residuals, init.ravel(), jac_sparsity=sparsity, x_scale='jac',
                        method='trf', max_nfev=200)
    return sol.x.reshape(n, 3)


def main():
    ap = odom_map.parser(__doc__)
    ap.add_argument('--band', type=float, nargs=2, default=(0.25, 1.8),
                    help='height above the floor matched as structure, m')
    ap.add_argument('--match-range', type=float, default=12.0)
    args = ap.parse_args()

    odom, clouds = read_bag(args.bag, args.cloud_topic, args.odom_topic)
    if len(odom) < 2 or not clouds:
        sys.exit('need odometry and clouds in the bag')
    t_odom, p_odom, q_odom = odom[:, 0], odom[:, 1:4], odom[:, 4:8]

    # keyframes from the odometry
    stamps = np.array([c[0] for c in clouds])
    inside = (stamps > t_odom[0]) & (stamps < t_odom[-1])
    ids = np.nonzero(inside)[0]
    p_c, q_c = interp_pose(t_odom, p_odom, q_odom, stamps[ids])
    odom2d = np.array([[p[0], p[1], yaw_of(q)] for p, q in zip(p_c, q_c)])
    keys = [0]
    for k in range(1, len(ids)):
        d = rel(odom2d[keys[-1]], odom2d[k])
        if math.hypot(d[0], d[1]) > KEY_DIST or abs(d[2]) > KEY_YAW:
            keys.append(k)
    print(f'{len(ids)} clouds, {len(keys)} keyframes')

    # floor height in the levelled base frame, from the first second of clouds
    z0 = np.concatenate([(clouds[ids[k]][1] @ level_rot(q_c[k]).T)[:, 2] for k in range(10)])
    floor_z, _ = find_floor(z0)
    print(f'floor {floor_z:+.3f} m below base_link')
    lv = [structure(clouds[ids[k]][1], q_c[k], floor_z, args.band, args.match_range)
          for k in keys]
    kf_odom = odom2d[keys]
    kf_t = stamps[ids][keys]

    poses = np.zeros_like(kf_odom)
    poses[0] = kf_odom[0]
    edges, loops = [], 0
    last_loop = -1e9
    dropped = 0
    for n in range(1, len(keys)):
        step = rel(kf_odom[n - 1], kf_odom[n])
        c, s = math.cos(poses[n - 1][2]), math.sin(poses[n - 1][2])
        pred = poses[n - 1] + np.array([c * step[0] - s * step[1],
                                        s * step[0] + c * step[1], step[2]])
        pred[2] = wrap(pred[2])
        src = lv[n][:, :2]
        target = sm.PlanarMap(submap(poses, lv, range(max(0, n - SUBMAP), n)), floor_z,
                              band=(-10, 10))
        init = sm.se2(*pred)
        m, score, fit, rmse = sm.match(target, src, init, pred[:2], search_xy=0.25,
                                       search_yaw=math.radians(3))
        est = np.array(sm.se2_params(m))
        # keep only what the walls actually constrain
        v, w = constrained(target, sm.apply(m, src))
        corr = est[:2] - pred[:2]
        for axis in range(2):
            if w[axis] < 0.1:
                corr -= (corr @ v[:, axis]) * v[:, axis]
                dropped += 1
        if score > 0.5 and fit > 0.5:
            poses[n] = np.array([pred[0] + corr[0], pred[1] + corr[1], est[2]])
        else:
            poses[n] = pred
        edges.append((n - 1, n, rel(poses[n - 1], poses[n]), np.array([20.0, 20.0, 60.0])))

        # loop closure
        if kf_t[n] - last_loop < 3.0:
            continue
        old = np.nonzero(kf_t[n] - kf_t >= LOOP_GAP_S)[0]
        if len(old) == 0:
            continue
        dist = np.linalg.norm(poses[old, :2] - poses[n, :2], axis=1)
        near = old[dist < LOOP_RADIUS]
        if len(near) < 3:
            continue
        centre = near[np.argmin(dist[dist < LOOP_RADIUS])]
        group = [i for i in range(max(0, centre - 15), min(len(keys), centre + 16))
                 if kf_t[n] - kf_t[i] >= LOOP_GAP_S]
        target = sm.PlanarMap(submap(poses, lv, group), floor_z, band=(-10, 10))
        m, score, fit, rmse = sm.match(target, src, sm.se2(*poses[n]), poses[n][:2],
                                       search_xy=1.5, search_yaw=math.radians(10))
        v, w = constrained(target, sm.apply(m, src))
        if score > 0.75 and fit > 0.7 and w[0] > 0.1:
            closed = np.array(sm.se2_params(m))
            edges.append((centre, n, rel(poses[centre], closed), np.array([10.0, 10.0, 40.0])))
            # re-optimise now so the next keyframes build on the corrected past
            poses[:n + 1] = optimise(poses[:n + 1], [e for e in edges if e[1] <= n])
            loops += 1
            last_loop = kf_t[n]
            print(f'  loop at t+{kf_t[n] - kf_t[0]:.0f} s: keyframe {n} -> {centre}, '
                  f'score {score:.2f}, fit {fit:.2f}, moved '
                  f'{np.linalg.norm(closed[:2] - poses[n][:2]):.2f} m')
    print(f'{loops} loop closures, {dropped} unconstrained corrections dropped')

    # map <- odom correction at each keyframe, interpolated to every odom sample
    corr = []
    for po, pc in zip(kf_odom, poses):
        dyaw = wrap(pc[2] - po[2])
        c, s = math.cos(dyaw), math.sin(dyaw)
        corr.append((pc[0] - (c * po[0] - s * po[1]), pc[1] - (s * po[0] + c * po[1]), dyaw))
    corr = np.array(corr)
    corr[:, 2] = np.unwrap(corr[:, 2])
    cx = np.interp(t_odom, kf_t, corr[:, 0])
    cy = np.interp(t_odom, kf_t, corr[:, 1])
    cyaw = np.interp(t_odom, kf_t, corr[:, 2])
    fixed = odom.copy()
    c, s = np.cos(cyaw), np.sin(cyaw)
    fixed[:, 1] = c * p_odom[:, 0] - s * p_odom[:, 1] + cx
    fixed[:, 2] = s * p_odom[:, 0] + c * p_odom[:, 1] + cy
    half = np.stack([np.zeros_like(cyaw), np.zeros_like(cyaw), np.sin(cyaw / 2),
                     np.cos(cyaw / 2)], 1)
    a, b = half, q_odom
    fixed[:, 7] = a[:, 3] * b[:, 3] - (a[:, :3] * b[:, :3]).sum(1)
    fixed[:, 4:7] = (a[:, 3:4] * b[:, :3] + b[:, 3:4] * a[:, :3] + np.cross(a[:, :3], b[:, :3]))
    np.save(args.out + '_keyframes.npy', np.column_stack([kf_t, kf_odom, poses]))
    odom_map.build(args, fixed, clouds)


if __name__ == '__main__':
    main()
