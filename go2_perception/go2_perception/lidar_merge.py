#!/usr/bin/env python3
"""The Go2's L1 and the Ouster OS1 as one cloud, in base_link.

    ros2 run go2_perception lidar_merge          # on the Orin

    /go2/lidar/points  (utlidar)   ─┐
                                    ├─▶ /go2/lidar/merged  (base_link, 10 Hz)
    /go2/ouster/points (os_sensor) ─┘

Why merge rather than pick one: they see different things. The OS1 has 32
level beams over 360 degrees and sees walls to 10+ m, which is what
localisation needs; the L1 on the head looks down in a dome and sees the ground
just in front of the feet, where the OS1's lowest beam passes over low
obstacles. Localisation and mapping read the merged cloud.

Each output carries the newest OS1 frame plus the L1 sweeps from the same
0.15 s, both moved into base_link through their measured mounts (L1: scan_match;
OS1: ~/go2_maps/ouster_extrinsic.txt from lidar_calibrate) with the robot's own
body cut out. The two sensors are not hardware-synchronised; at walking speed
0.1 s of mismatch is under 5 cm, below the map's resolution.
"""

import array
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

from go2_perception import camera_geometry as cg


def xyz(msg):
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = raw[:(len(raw) // msg.point_step) * msg.point_step].reshape(-1, msg.point_step)
    off = {f.name: f.offset for f in msg.fields}
    pts = np.stack([rows[:, off[a]:off[a] + 4].copy().view(np.float32).ravel()
                    for a in 'xyz'], 1)
    return pts[np.isfinite(pts).all(1)]


class LidarMerge(Node):

    def __init__(self):
        super().__init__('lidar_merge')
        from go2_localization.scan_match import R_BASE_LIDAR, T_BASE_LIDAR, outside_body
        self.r_l1, self.t_l1, self.outside_body = R_BASE_LIDAR, T_BASE_LIDAR, outside_body
        self.declare_parameter('ouster_extrinsic',
                               os.path.expanduser('~/go2_maps/ouster_extrinsic.txt'))
        self.declare_parameter('l1_window', 0.15)      # s of L1 sweeps per output
        self.declare_parameter('min_range', 0.35)
        self.declare_parameter('voxel', 0.0)          # 0 = keep every point
        ext = cg.load_extrinsic(str(self.get_parameter('ouster_extrinsic').value))
        self.calibrated = bool(ext['calibrated'])
        if not self.calibrated:
            self.get_logger().error('no calibrated Ouster mount: run lidar_calibrate first. '
                                    'Merging only the L1 until then.')
        self.r_os, self.t_os = cg.extrinsic_matrices(ext)
        self.window = float(self.get_parameter('l1_window').value)
        self.min_range = float(self.get_parameter('min_range').value)
        self.voxel = float(self.get_parameter('voxel').value)

        be = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(PointCloud2, '/go2/lidar/merged', be)
        self.l1 = []
        self.create_subscription(PointCloud2, '/go2/lidar/points', self.on_l1, be)
        self.create_subscription(PointCloud2, '/go2/ouster/points', self.on_os1, be)
        self.last_l1_publish = 0.0
        self.last_os1 = time.monotonic()

    def body_filter(self, base, sensor_pts):
        keep = self.outside_body(base) & (np.linalg.norm(sensor_pts, axis=1) > self.min_range)
        return base[keep]

    def on_l1(self, msg):
        pts = xyz(msg).astype(np.float64)
        base = self.body_filter(pts @ self.r_l1.T + self.t_l1, pts)
        now = time.monotonic()
        self.l1.append((now, base))
        self.l1 = [q for q in self.l1 if now - q[0] < self.window]
        # Without a calibrated OS1 -- or with the OS1 silent, unplugged or its
        # power off -- keep the output alive on the L1 alone. Publishing
        # nothing would take localisation and mapping down with the sensor.
        silent = now - self.last_os1 > 1.0
        if silent and self.calibrated and now - self.last_l1_publish > 5.0:
            self.get_logger().warning('no Ouster frames for %.0f s: merging the L1 alone'
                                      % (now - self.last_os1), throttle_duration_sec=30.0)
        if (not self.calibrated or silent) and now - self.last_l1_publish > 0.1:
            self.last_l1_publish = now
            self.publish(np.vstack([q[1] for q in self.l1]), msg.header.stamp)

    def on_os1(self, msg):
        self.last_os1 = time.monotonic()
        if not self.calibrated:
            return
        pts = xyz(msg).astype(np.float64)
        base = self.body_filter(pts @ self.r_os.T + self.t_os, pts)
        parts = [base] + [q[1] for q in self.l1]
        self.publish(np.vstack(parts), msg.header.stamp)

    def publish(self, pts, stamp):
        if self.voxel > 0:
            pts = cg.voxel_down(pts, self.voxel)
        pts = np.asarray(pts, np.float32)
        out = PointCloud2()
        out.header.stamp, out.header.frame_id = stamp, 'base_link'
        out.height, out.width = 1, len(pts)
        out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        out.is_bigendian, out.is_dense = False, True
        out.point_step, out.row_step = 12, 12 * len(pts)
        out.data = array.array('B', pts.tobytes())   # not bytes: slow on Foxy
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LidarMerge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
