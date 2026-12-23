#!/usr/bin/env python3
"""Accumulate registered scans into one map and save it as a PCD on exit.

    ./tools/cloud_to_pcd.py --out ~/go2_maps/lab.pcd          # Ctrl+C to save

Subscribes to FAST-LIO's /cloud_registered (every sweep already in the map
frame) and keeps one point per voxel. Also writes the trajectory from
/Odometry as a TUM file next to the map (<out>.tum), which evo reads.

Why not FAST-LIO's own saving: in this fork the accumulate-and-save block is
commented out, and the remaining path (publish.map_en + /map_save) re-serialises
the entire accumulated map on every sweep - quadratic in the length of the walk.
"""

import argparse
import signal

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2


class Accumulator(Node):

    def __init__(self, args):
        super().__init__('cloud_to_pcd')
        self.voxel = args.voxel
        self.cells = {}                   # voxel index -> (x, y, z, intensity)
        self.traj = []
        self.sweeps = 0
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PointCloud2, args.topic, self.on_cloud, qos)
        self.create_subscription(Odometry, args.odom_topic, self.on_odom, qos)
        self.create_timer(10.0, self.report)

    def on_cloud(self, msg):
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        rows = raw[:(len(raw) // msg.point_step) * msg.point_step].reshape(-1, msg.point_step)
        offs = {f.name: f.offset for f in msg.fields}
        cols = [rows[:, offs[a]:offs[a] + 4].copy().view(np.float32).ravel()
                for a in ('x', 'y', 'z')]
        inten = (rows[:, offs['intensity']:offs['intensity'] + 4].copy().view(np.float32).ravel()
                 if 'intensity' in offs else np.zeros(len(rows), np.float32))
        pts = np.column_stack(cols + [inten])
        pts = pts[np.isfinite(pts[:, :3]).all(axis=1)]
        keys = np.floor(pts[:, :3] / self.voxel).astype(np.int64)
        # First point wins per voxel: later sweeps only fill cells not seen yet,
        # so a moving person leaves one ghost, not a smear.
        _, first = np.unique(keys, axis=0, return_index=True)
        for k, p in zip(map(tuple, keys[first]), pts[first]):
            self.cells.setdefault(k, p)
        self.sweeps += 1

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.traj.append((t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def report(self):
        self.get_logger().info(f'{self.sweeps} sweeps, {len(self.cells)} voxels, '
                               f'{len(self.traj)} poses')

    def save(self, out):
        pts = np.array(list(self.cells.values()), dtype=np.float32).reshape(-1, 4)
        header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
                  'TYPE F F F F\nCOUNT 1 1 1 1\n'
                  f'WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                  f'POINTS {len(pts)}\nDATA binary\n')
        with open(out, 'wb') as f:
            f.write(header.encode())
            f.write(pts.tobytes())
        tum = out.rsplit('.', 1)[0] + '.tum'
        with open(tum, 'w') as f:
            for row in self.traj:
                f.write(' '.join(f'{v:.9f}' if i == 0 else f'{v:.6f}'
                                 for i, v in enumerate(row)) + '\n')
        return len(pts), tum


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--topic', default='/cloud_registered')
    ap.add_argument('--odom-topic', default='/Odometry')
    ap.add_argument('--voxel', type=float, default=0.05, help='m')
    args = ap.parse_args()

    rclpy.init()
    node = Accumulator(args)
    stop = {'now': False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(now=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True))
    while rclpy.ok() and not stop['now']:
        rclpy.spin_once(node, timeout_sec=0.1)
    n, tum = node.save(args.out)
    print(f'saved {n} points from {node.sweeps} sweeps -> {args.out} (+ {tum})')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
