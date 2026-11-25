#!/usr/bin/env python3
"""A map from one recorded walk, placed by the robot's own odometry.

    python3 tools/odom_map.py ~/go2_maps/lab_slim -o ~/go2_maps/lab
    # -> lab.pcd (3-D, for map_localizer), lab.tum (the walk), lab.pgm/.yaml (Nav2)

Why not FAST-LIO: on the first real walk (2026-09-11, a 31 x 12 m loop, 124 m)
half of every L1 sweep landed within 0.4 m of the sensor and 99 % within
4-10 m - the head-mounted L1 mostly sees the ground in front of the robot. With
nothing vertical in view, LiDAR-inertial odometry has no constraint along the
direction of travel: FAST-LIO over-measured the first 9 m by 27 %, then diverged
while walking straight and ended 60 km away. /utlidar/robot_odom, which also
fuses leg kinematics, closed the same loop to within 1.2 m.

So every sweep is placed with that odometry instead:

    p_map = T_map_odom * T_odom_base(t_sweep + t_point) * T_base_lidar * p_lidar

* T_base_lidar was measured, not assumed: Unitree's /utlidar/cloud_base is the
  same sweep moved into base_link, and matching the two point for point gives
  it with zero residual (see go2_localization/config/fast_lio_go2_real.yaml).
* cloud, imu and robot_odom are all stamped with the L1's own clock (201 s off
  the robot's system clock, but consistent among themselves), and the cloud
  stamp is the start of the sweep, so each point is de-skewed by interpolating
  the 151 Hz odometry at stamp + its `time` field.
* T_map_odom only moves the origin to where the walk started, heading along +x,
  so the map does not depend on where the robot was switched on.
"""
import argparse
import os
import sys

import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

# base_link <- utlidar_lidar (measured on the robot) and the robot's own body,
# from the one place they are defined. Found in the sourced workspace, or next
# to this file in the source tree.
try:
    from go2_localization.scan_match import R_BASE_LIDAR, T_BASE_LIDAR, outside_body
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    '..', 'go2_localization'))
    from go2_localization.scan_match import R_BASE_LIDAR, T_BASE_LIDAR, outside_body
from pcd_to_grid import find_floor, write_grid          # noqa: E402 (sibling in tools/)


def quat_to_rot(q):
    """(N, 4) x y z w -> (N, 3, 3)."""
    x, y, z, w = q.T
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1),
    ], -2)


def interp_pose(t_odom, p_odom, q_odom, t):
    """Odometry pose at times t: positions linear, quaternions normalised lerp
    (the gap between samples is 6.6 ms, so nlerp and slerp agree)."""
    i = np.clip(np.searchsorted(t_odom, t) - 1, 0, len(t_odom) - 2)
    a = ((t - t_odom[i]) / (t_odom[i + 1] - t_odom[i]))[:, None]
    p = p_odom[i] * (1 - a) + p_odom[i + 1] * a
    q0, q1 = q_odom[i], q_odom[i + 1].copy()
    q1[(q0 * q1).sum(1) < 0] *= -1          # same hemisphere before blending
    q = q0 * (1 - a) + q1 * a
    return p, q / np.linalg.norm(q, axis=1, keepdims=True)


def cloud_fields(msg):
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = raw[:(len(raw) // msg.point_step) * msg.point_step].reshape(-1, msg.point_step)
    off = {f.name: f.offset for f in msg.fields}
    col = lambda k: rows[:, off[k]:off[k] + 4].copy().view(np.float32).ravel()  # noqa: E731
    xyz = np.stack([col('x'), col('y'), col('z')], 1).astype(np.float64)
    # The merged L1 + Ouster cloud (go2_perception lidar_merge) carries neither
    # intensity nor per-point time; its frames are 0.1 s and placed whole.
    zeros = np.zeros(len(xyz))
    inten = col('intensity') if 'intensity' in off else zeros.astype(np.float32)
    dt = col('time').astype(np.float64) if 'time' in off else zeros
    return xyz, inten, dt


def read_bag(path, cloud_topic, odom_topic):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[cloud_topic, odom_topic]))
    odom, clouds = [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == odom_topic:
            m = deserialize_message(data, Odometry)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                         p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        else:
            m = deserialize_message(data, PointCloud2)
            clouds.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, *cloud_fields(m)))
    odom = np.array(sorted(odom))
    return odom, clouds


def write_pcd(path, xyz, intensity):
    data = np.hstack([xyz.astype(np.float32), intensity.astype(np.float32)[:, None]])
    with open(path, 'wb') as f:
        f.write(('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n'
                 'FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
                 f'WIDTH {len(data)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                 f'POINTS {len(data)}\nDATA binary\n').encode())
        f.write(data.tobytes())


def occupancy(sweeps, floor_z, res=0.05, band=(0.20, 0.60), max_ray=6.0, occ_ratio=0.35,
              min_hits=2, path_xy=None, path_radius=0.25):
    """Hit/miss occupancy grid for Nav2 from the placed sweeps.

    `sweeps` is a list of (sensor xyz, (N, 3) points) in the map frame. A point
    between band[0] and band[1] above the floor is a hit on its cell; every cell
    a ray crosses on the way to any point, at a height inside the band, is a
    miss. Occupied needs `min_hits` hits and hits >= occ_ratio * (hits + misses).

    Why counting, not "any point = obstacle": whoever walks beside the robot
    with the remote is in dozens of sweeps and left a trail of obstacles along
    the whole path; walls are hit from everywhere, but the cells a person stood
    in are crossed by hundreds of later rays. And why band[0] = 0.20 m: the
    corridor floor on the first map spreads -0.06..+0.12 m around its mean
    (tiles, gentle slopes, L1 noise), and the Go2 steps over 16 cm anyway.
    Returns (uint8 grid rows = y up, 0 occupied / 254 free / 205 unknown, x0, y0).
    """
    allp = np.vstack([p for _, p in sweeps])
    pad = 1.0
    # origin on a multiple of the resolution, or the costmap warns of aliasing
    x0, y0 = [np.floor((v - pad) / res) * res for v in allp[:, :2].min(0)]
    w = int(np.ceil((allp[:, 0].max() + pad - x0) / res))
    hgt = int(np.ceil((allp[:, 1].max() + pad - y0) / res))
    hits = np.zeros(w * hgt, dtype=np.int64)
    misses = np.zeros(w * hgt, dtype=np.int64)
    lo, hi = floor_z + band[0], floor_z + band[1]

    def cells(x, y):
        return ((y - y0) / res).astype(np.int64) * w + ((x - x0) / res).astype(np.int64)

    step = res / 2
    hit_idx, miss_idx, pending = [], [], 0

    def flush():
        nonlocal hits, misses, hit_idx, miss_idx, pending
        if hit_idx:
            hits += np.bincount(np.concatenate(hit_idx), minlength=w * hgt)
        if miss_idx:
            misses += np.bincount(np.concatenate(miss_idx), minlength=w * hgt)
        hit_idx, miss_idx, pending = [], [], 0

    for origin, pts in sweeps:
        in_band = (pts[:, 2] > lo) & (pts[:, 2] < hi)
        hit_idx.append(cells(pts[in_band, 0], pts[in_band, 1]))
        # one ray per 10 cm voxel of the sweep is plenty for the misses
        d2 = np.linalg.norm(pts[:, :2] - origin[:2], axis=1)
        ray = pts[d2 < max_ray]
        _, first = np.unique(np.floor(ray / 0.10).astype(np.int64), axis=0, return_index=True)
        ray = ray[first]
        if not len(ray):
            continue
        length = np.linalg.norm(ray[:, :2] - origin[:2], axis=1)
        k = np.arange(int(np.ceil(max_ray / step)))
        t = (k[None, :] * step) / np.maximum(length[:, None], 1e-6)       # (rays, samples)
        # stop short of the end cell, which is the hit itself
        ok = t < 1.0 - 1.5 * res / np.maximum(length[:, None], 1e-6)
        sx = origin[0] + t * (ray[:, 0:1] - origin[0])
        sy = origin[1] + t * (ray[:, 1:2] - origin[1])
        sz = origin[2] + t * (ray[:, 2:3] - origin[2])
        ok &= (sz > lo) & (sz < hi)                  # only where the ray is in the band
        miss_idx.append(cells(sx[ok], sy[ok]))
        pending += int(ok.sum())
        if pending > 20_000_000:
            flush()
    flush()

    hits, misses = hits.reshape(hgt, w), misses.reshape(hgt, w)
    occupied = (hits >= min_hits) & (hits >= occ_ratio * (hits + misses))
    free = (misses > 0) & ~occupied
    if path_xy is not None:                          # where the robot stood is free
        yy, xx = np.mgrid[0:hgt, 0:w]
        for px_, py_ in path_xy[::10]:
            cx, cy = (px_ - x0) / res, (py_ - y0) / res
            r = int(path_radius / res) + 1
            sl = (slice(max(0, int(cy) - r), int(cy) + r + 1), slice(max(0, int(cx) - r), int(cx) + r + 1))
            disk = (xx[sl] - cx) ** 2 + (yy[sl] - cy) ** 2 <= (path_radius / res) ** 2
            free[sl] |= disk
            occupied[sl] &= ~disk
    img = np.full((hgt, w), 205, dtype=np.uint8)
    img[free] = 254
    img[occupied] = 0
    return img, x0, y0


def parser(description=__doc__):
    ap = argparse.ArgumentParser(description=description,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('-o', '--out', required=True, help='output prefix: <out>.pcd, <out>.tum')
    ap.add_argument('--cloud-topic', default='/utlidar/cloud')
    ap.add_argument('--odom-topic', default='/utlidar/robot_odom')
    ap.add_argument('--blind', type=float, default=0.35,
                    help='drop returns closer than this to the sensor: the robot itself')
    ap.add_argument('--max-range', type=float, default=15.0,
                    help='drop returns farther than this: few and noisy on the L1')
    ap.add_argument('--voxel', type=float, default=0.05, help='map resolution in metres')
    ap.add_argument('--cloud-in-base', action='store_true',
                    help='the cloud is already in base_link with the body removed '
                         '(/go2/lidar/merged); skip the L1 extrinsic')
    # People walking past during the survey are in dozens of sweeps and leave a
    # smear of points in the 3-D map that map_localizer then tries to match
    # against. The same hit/miss counting that keeps them out of the Nav2 grid
    # can clear them out of the cloud: a cell later crossed by many rays was
    # empty, whatever was standing in it at the time.
    ap.add_argument('--keep-dynamic', dest='remove_dynamic', action='store_false',
                    help='keep points in cells the LiDAR later saw through '
                         '(people, a moved chair)')
    ap.add_argument('--dynamic-band', type=float, nargs=2, default=(0.10, 2.00),
                    metavar=('LOW', 'HIGH'),
                    help='height above the floor searched for moving things, m')
    ap.add_argument('--no-grid', dest='grid', action='store_false',
                    help='skip the 2-D occupancy grid (<out>.pgm/.yaml) for Nav2')
    ap.add_argument('--obstacle-band', type=float, nargs=2, default=(0.20, 0.60),
                    metavar=('LOW', 'HIGH'), help='height above the floor that blocks the robot, m')
    return ap


def clear_dynamic(sweeps, points, intensity, floor_z, res, band, path_xy=None):
    """Drop points standing in cells the LiDAR later saw straight through.

    Anything that moved -- a person crossing in front, a chair pushed aside --
    is hit from a few poses and then rayed through from many, so the same
    hit/miss count that decides the Nav2 grid decides this too. Walls are hit
    from everywhere and never rayed through, so they stay.
    """
    img, x0, y0 = occupancy(sweeps, floor_z, res, band, path_xy=path_xy)
    hgt, w = img.shape
    cols = ((points[:, 0] - x0) / res).astype(np.int64)
    rows = ((points[:, 1] - y0) / res).astype(np.int64)
    inside = (rows >= 0) & (rows < hgt) & (cols >= 0) & (cols < w)
    in_band = ((points[:, 2] > floor_z + band[0]) & (points[:, 2] < floor_z + band[1]))
    seen_through = np.zeros(len(points), bool)
    seen_through[inside] = img[rows[inside], cols[inside]] == 254        # free
    drop = seen_through & in_band
    return points[~drop], intensity[~drop], int(drop.sum())


def main():
    args = parser().parse_args()
    odom, clouds = read_bag(args.bag, args.cloud_topic, args.odom_topic)
    if len(odom) < 2 or not clouds:
        sys.exit(f'need {args.odom_topic} and {args.cloud_topic} in the bag; '
                 f'got {len(odom)} odometry samples and {len(clouds)} sweeps')
    build(args, odom, clouds)


def build(args, odom, clouds):
    """Place every sweep with `odom` ((N, 8) t x y z qx qy qz qw) and write
    <out>.pcd, .tum and, unless --no-grid, .pgm/.yaml."""
    t_odom, p_odom, q_odom = odom[:, 0], odom[:, 1:4], odom[:, 4:8]

    # Origin at the start of the walk, heading along +x, gravity kept as is.
    q0 = q_odom[0]
    yaw0 = np.arctan2(2 * (q0[3] * q0[2] + q0[0] * q0[1]), 1 - 2 * (q0[1] ** 2 + q0[2] ** 2))
    c, s = np.cos(-yaw0), np.sin(-yaw0)
    R_map_odom = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    t_map_odom = -R_map_odom @ p_odom[0]

    keys_all, xyz_all, int_all, sweeps = [], [], [], []
    traj, used, skipped = [], 0, 0
    for stamp, xyz, inten, dt in clouds:
        r = np.linalg.norm(xyz, axis=1)
        keep = np.isfinite(r) & (r > args.blind) & (r < args.max_range)
        if not args.cloud_in_base:
            keep[keep] &= outside_body(xyz[keep] @ R_BASE_LIDAR.T + T_BASE_LIDAR)
        t_pts = stamp + dt[keep]
        if len(t_pts) == 0 or t_pts.min() < t_odom[0] or t_pts.max() > t_odom[-1]:
            skipped += 1                      # no odometry to place it with
            continue
        p, q = interp_pose(t_odom, p_odom, q_odom, t_pts)
        in_base = xyz[keep] if args.cloud_in_base else xyz[keep] @ R_BASE_LIDAR.T + T_BASE_LIDAR
        in_odom = np.einsum('nij,nj->ni', quat_to_rot(q), in_base) + p
        in_map = in_odom @ R_map_odom.T + t_map_odom
        keys_all.append(np.floor(in_map / args.voxel).astype(np.int64))
        xyz_all.append(in_map)
        int_all.append(inten[keep])
        pb, qb = interp_pose(t_odom, p_odom, q_odom, np.array([stamp]))
        traj.append((stamp, *(R_map_odom @ pb[0] + t_map_odom), *qb[0]))
        sensor = R_map_odom @ (pb[0] + quat_to_rot(qb)[0] @ T_BASE_LIDAR) + t_map_odom
        sweeps.append((sensor, in_map))
        used += 1

    keys = np.concatenate(keys_all)
    xyz = np.concatenate(xyz_all)
    inten = np.concatenate(int_all)
    # One point per voxel: the centroid of what fell in it.
    _, inv, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    cent = np.zeros((len(counts), 3))
    np.add.at(cent, inv, xyz)
    cent /= counts[:, None]
    ci = np.zeros(len(counts))
    np.add.at(ci, inv, inten)
    ci /= counts

    floor_guess, _ = find_floor(cent[:, 2])
    if args.remove_dynamic:
        cent, ci, dropped = clear_dynamic(sweeps, cent, ci, floor_guess, args.voxel,
                                          tuple(args.dynamic_band), path_xy=None)
        print(f'dynamic removal: dropped {dropped} points the LiDAR later saw through '
              f'({100.0 * dropped / max(1, dropped + len(cent)):.1f} % of the cloud)')
    write_pcd(args.out + '.pcd', cent, ci)
    # TUM trajectory; the yaw of the map frame is applied to the orientation too.
    with open(args.out + '.tum', 'w') as f:
        qz = np.array([0, 0, np.sin(-yaw0 / 2), np.cos(-yaw0 / 2)])
        for st, x, y, z, qx, qy, qz_, qw in traj:
            a = qz
            b = np.array([qx, qy, qz_, qw])
            # quaternion product a * b (x y z w)
            w = a[3] * b[3] - a[:3] @ b[:3]
            v = a[3] * b[:3] + b[3] * a[:3] + np.cross(a[:3], b[:3])
            f.write(f'{st:.6f} {x:.4f} {y:.4f} {z:.4f} {v[0]:.6f} {v[1]:.6f} {v[2]:.6f} {w:.6f}\n')

    path = np.array([t[1:3] for t in traj])
    length = np.linalg.norm(np.diff(path, axis=0), axis=1).sum()
    ext = cent.max(0) - cent.min(0)
    print(f'{used} sweeps placed ({skipped} outside the odometry), {len(xyz)} points '
          f'-> {len(cent)} at {args.voxel:g} m -> {args.out}.pcd (+ .tum)')
    print(f'walk {length:.1f} m, ends {np.linalg.norm(path[-1] - path[0]):.2f} m from where it started; '
          f'map {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} m')

    if args.grid:
        floor, share = find_floor(cent[:, 2])
        print(f'floor at z={floor:+.3f} m ({100 * share:.0f} % of points in that layer); '
              f'counting hits and misses over {used} sweeps ...')
        img, x0, y0 = occupancy(sweeps, floor, args.voxel, tuple(args.obstacle_band),
                                path_xy=path)
        write_grid(args.out, img, x0, y0, args.voxel)


if __name__ == '__main__':
    main()
