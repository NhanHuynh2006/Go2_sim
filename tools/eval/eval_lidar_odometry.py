#!/usr/bin/env python3
"""LiDAR odometry candidates against the LiDAR SLAM trajectory of a real walk.

    <venv with kiss-icp>/python tools/eval/eval_lidar_odometry.py ~/go2_eval/yard_walk.npz

The dataset comes from a recorded walk (tools/eval/dump_walk.py): the merged
L1 + OS1 cloud in base_link, the Go2's own odometry, its IMUs. The reference is
the keyframe trajectory tools/slam_map.py produced from the same walk (scan to
submap matching plus three loop closures) -- not ground truth, but the best
estimate of where the robot really went, and independent of every candidate.
"""
import argparse
import math
import time

import numpy as np


def yaw_of_quat(q):
    x, y, z, w = q.T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def compare(name, t_est, xy_est, yaw_est, kf, runtime=None):
    t = kf[:, 0]
    inside = (t >= t_est[0]) & (t <= t_est[-1])
    t = t[inside]
    ref_xy, ref_yaw = kf[inside, 4:6], np.unwrap(kf[inside, 6])
    yaw = np.interp(t, t_est, np.unwrap(yaw_est))
    xy = np.stack([np.interp(t, t_est, xy_est[:, 0]), np.interp(t, t_est, xy_est[:, 1])], 1)
    # express both in the frame of their first pose, so a different origin does not count
    def local(xy_, yaw_):
        c, s = math.cos(-yaw_[0]), math.sin(-yaw_[0])
        d = xy_ - xy_[0]
        return np.stack([c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1]], 1), yaw_ - yaw_[0]
    e_xy, e_yaw = local(xy, yaw)
    r_xy, r_yaw = local(ref_xy, ref_yaw)
    head = np.degrees(e_yaw - r_yaw)
    pos = np.linalg.norm(e_xy - r_xy, axis=1)
    length = np.linalg.norm(np.diff(r_xy, axis=0), axis=1).sum()
    est_len = np.linalg.norm(np.diff(e_xy, axis=0), axis=1).sum()
    line = ('%-34s heading: end %+5.1f max %4.1f deg, %.2f deg/min | position: end %5.2f m, '
            'max %5.2f m (%.1f %% of %.0f m) | length x%.3f'
            % (name, head[-1], np.abs(head).max(), 60 * np.polyfit(t - t[0], head, 1)[0],
               pos[-1], pos.max(), 100 * pos.max() / length, length, est_len / length))
    if runtime is not None:
        line += ' | %.1f ms/frame (p90 %.1f)' % (1e3 * np.median(runtime), 1e3 * np.percentile(runtime, 90))
    print(line)


def run_kiss(data, name, max_range, voxel, input_voxel, threads=4, every=1):
    from kiss_icp.config import load_config
    from kiss_icp.kiss_icp import KissICP
    from kiss_icp.voxelization import voxel_down_sample
    cfg = load_config(None)
    cfg.data.max_range, cfg.data.min_range, cfg.data.deskew = max_range, 0.4, False
    cfg.mapping.voxel_size = voxel
    cfg.registration.max_num_threads = threads
    odom = KissICP(config=cfg)
    times, lengths, pts = data['times'], data['lengths'], data['points'].astype(np.float64)
    starts = np.concatenate([[0], np.cumsum(lengths)])
    out, run = [], []
    for i in range(0, len(times), every):
        frame = pts[starts[i]:starts[i + 1]]
        if input_voxel:
            frame = voxel_down_sample(frame, input_voxel)
        t0 = time.perf_counter()
        odom.register_frame(frame, np.zeros(len(frame)))
        run.append(time.perf_counter() - t0)
        p = odom.last_pose
        out.append((times[i], p[0, 3], p[1, 3], math.atan2(p[1, 0], p[0, 0])))
    out = np.array(out)
    return name, out[:, 0], out[:, 1:3], out[:, 3], np.array(run)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dataset')
    ap.add_argument('--keyframes', default=None)
    args = ap.parse_args()
    data = np.load(args.dataset)
    kf = np.load(args.keyframes or args.dataset.replace('yard_walk.npz', 'yard_keyframes.npy'))
    od = data['odom']
    compare('Unitree leg odometry (/go2/odom)', od[:, 0], od[:, 1:3], yaw_of_quat(od[:, 4:8]), kf)
    # exactly what runs on the robot
    import os
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'go2_localization'))
    from go2_localization.lidar_core import LidarOdometry
    lio = LidarOdometry()
    starts = np.concatenate([[0], np.cumsum(data['lengths'])])
    pts = data['points'].astype(np.float64)
    out, run = [], []
    for i, t in enumerate(data['times']):
        t0 = time.perf_counter()
        P = lio.update(pts[starts[i]:starts[i + 1]])
        run.append(time.perf_counter() - t0)
        out.append((t, P[0, 3], P[1, 3], math.atan2(P[1, 0], P[0, 0])))
    out = np.array(out)
    compare('lidar_core.LidarOdometry (robot)', out[:, 0], out[:, 1:3], out[:, 3], kf, np.array(run))
    for cfg in [('KISS default-ish (r40, v1.0)', 40.0, 1.0, 0.0),
                ('KISS r30 v0.6 in0.15', 30.0, 0.6, 0.15),
                ('KISS r40 v1.0 in0.25', 40.0, 1.0, 0.25),
                ('KISS r25 v0.5 in0.10', 25.0, 0.5, 0.10)]:
        name, t, xy, yaw, run = run_kiss(data, *cfg)
        compare(name, t, xy, yaw, kf, run)


if __name__ == '__main__':
    main()
