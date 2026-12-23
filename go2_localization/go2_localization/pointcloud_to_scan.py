#!/usr/bin/env python3
"""Flatten a 3D point cloud into a 2D LaserScan (for slam_toolbox / Nav2).

Equivalent to ros-humble-pointcloud-to-laserscan, in ~100 lines of numpy, so the
2D SLAM path works without an apt install. If that package *is* present, prefer
it — this node exists so a missing system dependency cannot block Phase 2.

    ros2 run go2_localization pointcloud_to_scan --ros-args \\
        -p cloud_topic:=/velodyne_points/points -p scan_topic:=/scan \\
        -p use_sim_time:=true

By default the height band is applied in a **gravity-aligned** frame, not in the
sensor's own. A trotting quadruped pitches and rolls several degrees, which tilts
the sensor's band into the ground: those returns get marked as obstacles, and
because they land under the robot Nav2's planner then refuses every goal with
"starting point in lethal space". Rotating the points by the sensor's current
attitude before slicing removes the whole class of error. Set `stabilize:=false`
to slice in the sensor frame instead (one less TF lookup).
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener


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
        # 0.75 m, not 0.3: the Velodyne sits on the robot and sees its own body
        # and legs. 143 of 706 returns in a typical scan came from closer than
        # 0.7 m, and Nav2's costmap marked them as obstacles *underneath* the
        # robot - the planner then refused every goal with "starting point in
        # lethal space". The Go2 is ~0.7 m long, so anything inside 0.75 m of the
        # sensor is the robot itself.
        self.declare_parameter('range_min', 0.75)
        self.declare_parameter('range_max', 30.0)
        self.declare_parameter('scan_time', 0.1)
        self.declare_parameter('stabilize', True)
        self.declare_parameter('gravity_frame', 'odom')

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
        self.stabilize = bool(p('stabilize').value)
        self.gravity_frame = p('gravity_frame').value
        self.n_bins = int(np.ceil((self.a_max - self.a_min) / self.a_inc))

        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=5,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)
        self.warned = False
        self.pub = self.create_publisher(LaserScan, p('scan_topic').value, qos)
        self.sub = self.create_subscription(
            PointCloud2, p('cloud_topic').value, self.cb, qos)
        self.get_logger().info(
            f'{p("cloud_topic").value} -> {p("scan_topic").value}, '
            f'{self.n_bins} bins, height band [{self.min_h}, {self.max_h}] m')

    def _gravity_height(self, msg, x, y, z):
        """Height of each point above the sensor, measured along gravity.

        Returns the raw z when stabilisation is off or the transform is not
        available yet - a missing transform must not silently drop every point.
        """
        if not self.stabilize:
            return z
        try:
            rot = self.buf.lookup_transform(
                self.gravity_frame, msg.header.frame_id,
                rclpy.time.Time()).transform.rotation
        except Exception:
            if not self.warned:
                self.warned = True
                self.get_logger().warning(
                    f'no {self.gravity_frame} -> {msg.header.frame_id} transform yet; '
                    'slicing in the sensor frame until it appears')
            return z
        # Only the third row of the rotation matrix is needed to get world z.
        qx, qy, qz, qw = rot.x, rot.y, rot.z, rot.w
        r20 = 2.0 * (qx * qz - qy * qw)
        r21 = 2.0 * (qy * qz + qx * qw)
        r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
        return r20 * x + r21 * y + r22 * z

    def cb(self, msg: PointCloud2):
        # read_points (structured) rather than read_points_numpy: the Velodyne
        # cloud mixes float32 xyz with a uint16 "ring", which the unstructured
        # reader rejects outright.
        pts = point_cloud2.read_points(
            msg, field_names=('x', 'y', 'z'), skip_nans=True)
        # skip_nans drops NaN but not inf, and inf * 0 is NaN in the rotation
        # below, which then silently fails every comparison.
        if len(pts):
            pts = pts[np.isfinite(pts['x']) & np.isfinite(pts['y'])
                      & np.isfinite(pts['z'])]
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
            h = self._gravity_height(msg, x, y, z)
            keep = (h > self.min_h) & (h < self.max_h)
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
