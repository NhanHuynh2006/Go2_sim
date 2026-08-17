#!/usr/bin/env python3
"""Flatten a 3D point cloud into a 2D LaserScan (for slam_toolbox / Nav2).

Equivalent to ros-humble-pointcloud-to-laserscan, in ~100 lines of numpy, so the
2D SLAM path works without an apt install. If that package *is* present, prefer
it — this node exists so a missing system dependency cannot block Phase 2.

    ros2 run go2_localization pointcloud_to_scan --ros-args \\
        -p cloud_topic:=/velodyne_points/points -p scan_topic:=/scan \\
        -p use_sim_time:=true

Points are used in the cloud's own frame (the Velodyne sits level on the trunk),
so no TF lookup is needed; min_height/max_height slice the band around the body.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2


class PointCloudToScan(Node):

    def __init__(self):
        super().__init__('pointcloud_to_scan')

        self.declare_parameter('cloud_topic', '/velodyne_points/points')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('target_frame', '')     # '' = keep the cloud frame
        self.declare_parameter('min_height', -0.2)
        self.declare_parameter('max_height', 0.5)
        self.declare_parameter('angle_min', -np.pi)
        self.declare_parameter('angle_max', np.pi)
        self.declare_parameter('angle_increment', np.pi / 360.0)   # 0.5 deg
        self.declare_parameter('range_min', 0.3)
        self.declare_parameter('range_max', 30.0)
        self.declare_parameter('scan_time', 0.1)

        p = self.get_parameter
        self.min_h = float(p('min_height').value)
        self.max_h = float(p('max_height').value)
        self.a_min = float(p('angle_min').value)
        self.a_max = float(p('angle_max').value)
        self.a_inc = float(p('angle_increment').value)
        self.r_min = float(p('range_min').value)
        self.r_max = float(p('range_max').value)
        self.scan_time = float(p('scan_time').value)
        self.target_frame = p('target_frame').value
        self.n_bins = int(np.ceil((self.a_max - self.a_min) / self.a_inc))

        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=5,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(LaserScan, p('scan_topic').value, qos)
        self.sub = self.create_subscription(
            PointCloud2, p('cloud_topic').value, self.cb, qos)
        self.get_logger().info(
            f'{p("cloud_topic").value} -> {p("scan_topic").value}, '
            f'{self.n_bins} bins, height band [{self.min_h}, {self.max_h}] m')

    def cb(self, msg: PointCloud2):
        # read_points (structured) rather than read_points_numpy: the Velodyne
        # cloud mixes float32 xyz with a uint16 "ring", which the unstructured
        # reader rejects outright.
        pts = point_cloud2.read_points(
            msg, field_names=('x', 'y', 'z'), skip_nans=True)
        scan = LaserScan()
        scan.header = msg.header
        if self.target_frame:
            scan.header.frame_id = self.target_frame
        scan.angle_min = self.a_min
        scan.angle_max = self.a_max
        scan.angle_increment = self.a_inc
        scan.time_increment = 0.0
        scan.scan_time = self.scan_time
        scan.range_min = self.r_min
        scan.range_max = self.r_max
        ranges = np.full(self.n_bins, np.inf, dtype=np.float32)

        if len(pts):
            x, y, z = pts['x'], pts['y'], pts['z']
            keep = (z > self.min_h) & (z < self.max_h)
            x, y = x[keep], y[keep]
            r = np.hypot(x, y)
            keep = (r > self.r_min) & (r < self.r_max)
            x, y, r = x[keep], y[keep], r[keep]
            if len(r):
                ang = np.arctan2(y, x)
                keep = (ang >= self.a_min) & (ang <= self.a_max)
                ang, r = ang[keep], r[keep]
                idx = ((ang - self.a_min) / self.a_inc).astype(np.int32)
                idx = np.clip(idx, 0, self.n_bins - 1)
                # Nearest return wins in each angular bin.
                np.minimum.at(ranges, idx, r.astype(np.float32))

        scan.ranges = ranges.tolist()
        self.pub.publish(scan)


def main():
    rclpy.init()
    node = PointCloudToScan()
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
