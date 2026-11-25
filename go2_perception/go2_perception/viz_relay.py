#!/usr/bin/env python3
"""Light copies of the heavy clouds, for the operator's twin.

    ros2 run go2_perception viz_relay        # on the Orin

The digital twin wants to *show* the LiDAR. It does not need 128 kB of it ten
times a second, and asking for that over Wi-Fi is how the link was saturated
before (odometry fell from 151 Hz to 4 Hz and the gait stuttered). This node
subscribes on the robot, voxelises, throttles, and republishes:

    /go2/lidar/points      -> /go2/lidar/points_viz   (2 Hz, 8 cm voxels)

A few kilobytes a second. The twin subscribes to the _viz topic only.
"""

# array.array, not bytes: on Foxy, assigning bytes to a uint8[] message field
# validates every element in Python -- measured 182 ms for one 640x480 colour
# image, against 0.2 ms for array.array. It held the camera to 3 Hz.
import array
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField


def cloud_xyz(msg):
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = raw[:(len(raw) // msg.point_step) * msg.point_step].reshape(-1, msg.point_step)
    off = {f.name: f.offset for f in msg.fields}
    return np.stack([rows[:, off[a]:off[a] + 4].copy().view(np.float32).ravel()
                     for a in 'xyz'], 1)


class VizRelay(Node):

    def __init__(self):
        super().__init__('viz_relay')
        self.declare_parameter('input', '/go2/lidar/points')
        self.declare_parameter('output', '/go2/lidar/points_viz')
        self.declare_parameter('rate', 2.0)
        self.declare_parameter('voxel', 0.08)
        # In base_link, not the sensor frame. The twin has no TF for 'utlidar'
        # -- the robot's L1 mount lives in scan_match, not in the TF tree the
        # laptop builds - so RViz queued every sweep waiting for a transform
        # that never came, grew, and was killed by the OOM killer (2026-09-16).
        self.declare_parameter('to_base_link', True)
        self.period = 1.0 / max(0.1, float(self.get_parameter('rate').value))
        self.voxel = float(self.get_parameter('voxel').value)
        self.last = 0.0
        self.to_base = bool(self.get_parameter('to_base_link').value)
        if self.to_base:
            from go2_localization.scan_match import R_BASE_LIDAR, T_BASE_LIDAR
            self.r, self.t = R_BASE_LIDAR, T_BASE_LIDAR
        be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(PointCloud2, str(self.get_parameter('output').value), be)
        self.create_subscription(PointCloud2, str(self.get_parameter('input').value),
                                 self.on_cloud, be)

    def on_cloud(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last < self.period:
            return
        self.last = now
        pts = cloud_xyz(msg)
        pts = pts[np.isfinite(pts).all(1)]
        if len(pts):
            keys = np.floor(pts / self.voxel).astype(np.int64)
            _, first = np.unique(keys, axis=0, return_index=True)
            pts = pts[first]
        if self.to_base and len(pts):
            pts = pts.astype(np.float64) @ self.r.T + self.t
        out = PointCloud2()
        out.header = msg.header
        if self.to_base:
            out.header.frame_id = 'base_link'
        out.height, out.width = 1, len(pts)
        out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        out.is_bigendian, out.is_dense = False, True
        out.point_step, out.row_step = 12, 12 * len(pts)
        out.data = array.array('B', np.asarray(pts, np.float32).tobytes())
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = VizRelay()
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
