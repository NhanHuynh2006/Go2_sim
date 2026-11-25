#!/usr/bin/env python3
"""3-D map localisation (go2_localization.lidar_core.MapLocalizer) on a real walk.

    <venv>/python tools/eval/eval_map_localizer.py ~/go2_eval/yard_walk.npz ~/go2_maps/yard.pcd

Scenarios, each reported against the SLAM keyframes of the same walk:
  lio        KISS-ICP odometry, started 0.5 m / 5 deg off
  leg        the Go2's own odometry (drifts 1.9 deg/min) -- can the map hold it?
  crowd      KISS odometry, with everything within 2.5 m in a 150 deg sector cut
             out of every scan for the middle minute (people around the robot)
  bad-init   started 1.5 m / 25 deg off
"""
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'go2_localization'))
from go2_localization.lidar_core import LidarOdometry, MapLocalizer, rot_z   # noqa: E402


def read_pcd(path):
    raw = open(path, 'rb').read()
    i = raw.index(b'DATA binary\n') + len(b'DATA binary\n')
    header = raw[:i].decode()
    fields = header.split('FIELDS')[1].split('\n')[0].split()
    return np.frombuffer(raw[i:], np.float32).reshape(-1, len(fields))[:, :3].astype(np.float64)


def quat_T(p, q):
    x, y, z, w = q
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = p
    return T


def truth_at(kf, t, odom0=None):
    """SLAM pose at time t, in the frame of the map files.

    slam_map's keyframes are in the corrected *odometry* frame; odom_map.build
    then moves the origin of the map to the first odometry pose of the walk
    (position, including height, and heading). Forgetting that put every scan
    3 m, 3 deg and 0.32 m off its own map.
    """
    x = np.interp(t, kf[:, 0], kf[:, 4])
    y = np.interp(t, kf[:, 0], kf[:, 5])
    yaw = np.interp(t, kf[:, 0], np.unwrap(kf[:, 6]))
    if odom0 is not None:
        x0, y0, yaw0 = odom0
        c, s = math.cos(-yaw0), math.sin(-yaw0)
        x, y = c * (x - x0) - s * (y - y0), s * (x - x0) + c * (y - y0)
        yaw = yaw - yaw0
    return x, y, yaw


def odom_origin(od):
    q = od[0, 4:8]
    return od[0, 1], od[0, 2], math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))


def run(data, kf, map_pts, scenario):
    times, lengths = data['times'], data['lengths']
    starts = np.concatenate([[0], np.cumsum(lengths)])
    pts_all = data['points'].astype(np.float64)
    od = data['odom']
    lio = LidarOdometry()
    loc = MapLocalizer(map_pts)
    t0 = times[0]
    rng = np.random.default_rng(0)
    errs, fits, run_ms, states = [], [], [], []
    init_off = (1.5, math.radians(25)) if scenario == 'bad-init' else (0.5, math.radians(5))
    started = False
    for i in range(len(times)):
        t = times[i]
        if t < kf[0, 0] or t > kf[-1, 0]:
            continue
        scan = pts_all[starts[i]:starts[i + 1]]
        if scenario == 'crowd' and 60 < t - t0 < 120:
            ang = np.arctan2(scan[:, 1], scan[:, 0])
            centre = rng.uniform(-math.pi, math.pi)
            cut = (np.hypot(scan[:, 0], scan[:, 1]) < 2.5) & \
                  (np.abs((ang - centre + math.pi) % (2 * math.pi) - math.pi) < math.radians(75))
            scan = scan[~cut]
        T_lio = lio.update(scan)
        if scenario == 'leg':
            k = min(np.searchsorted(od[:, 0], t), len(od) - 1)
            T_odom = quat_T(od[k, 1:4], od[k, 4:8])
        else:
            T_odom = T_lio
        if i % 2:                                   # 5 Hz, as on the robot
            loc.stack.append((T_odom.copy(), scan))
            continue
        x, y, yaw = truth_at(kf, t, odom_origin(od))
        if not started:
            loc.stack.append((T_odom.copy(), scan))
            if len(loc.stack) < 3:
                continue
            G = np.eye(4)
            G[:3, :3] = rot_z(yaw + init_off[1])[:3, :3]
            G[:3, :3] = G[:3, :3] @ np.linalg.inv(rot_z(math.atan2(T_odom[1, 0], T_odom[0, 0])))[:3, :3] @ T_odom[:3, :3]
            G[:2, 3] = (x + init_off[0], y)
            G[2, 3] = T_odom[2, 3] - od[0, 3] if scenario == 'leg' else 0.0
            s = time.perf_counter()
            started = loc.initialise(G, T_odom)
            print('   %s: initialise %s in %.2f s (fitness %.2f)' % (scenario, 'ok' if started else 'FAILED', time.perf_counter() - s, loc.last.get('fitness', 0)))
            if not started:
                return
            continue
        s = time.perf_counter()
        loc.update(scan, T_odom)
        run_ms.append(1e3 * (time.perf_counter() - s))
        P = loc.pose(T_odom)
        e = math.hypot(P[0, 3] - x, P[1, 3] - y)
        eyaw = math.degrees((math.atan2(P[1, 0], P[0, 0]) - yaw + math.pi) % (2 * math.pi) - math.pi)
        errs.append((t - t0, e, eyaw)); fits.append(loc.last.get('fitness', 0)); states.append(loc.healthy)
    errs = np.array(errs); fits = np.array(fits)
    print('%-9s position err median %.2f p95 %.2f max %.2f m | yaw err p95 %.1f max %.1f deg | '
          'fitness median %.2f p5 %.2f | unhealthy %.1f %% | %.0f ms/update (p90 %.0f)'
          % (scenario, np.median(errs[:, 1]), np.percentile(errs[:, 1], 95), errs[:, 1].max(),
             np.percentile(np.abs(errs[:, 2]), 95), np.abs(errs[:, 2]).max(), np.median(fits),
             np.percentile(fits, 5), 100 * (1 - np.mean(states)), np.median(run_ms),
             np.percentile(run_ms, 90)))
    bad = errs[errs[:, 1] > 0.5]
    if len(bad):
        print('          >0.5 m at t =', np.round(bad[:10, 0]).tolist())


def main():
    data = np.load(sys.argv[1])
    map_pts = read_pcd(sys.argv[2])
    kf = np.load(sys.argv[3] if len(sys.argv) > 3 else sys.argv[1].replace('yard_walk.npz', 'yard_keyframes.npy'))
    for scenario in (sys.argv[4].split(',') if len(sys.argv) > 4 else ['lio', 'leg', 'crowd', 'bad-init']):
        run(data, kf, map_pts, scenario)


if __name__ == '__main__':
    main()
