"""Make the Gazebo LiDAR cloud usable by 3D LiDAR odometry.

Two things the simulated sensor gets wrong for every de-skewing pipeline
(FAST-LIO2, LIO-SAM, KISS-ICP):

**No per-point timestamp.** `gz-sensors` publishes x, y, z, intensity and ring
and nothing else, so a de-skewing pipeline has to treat a 100 ms sweep as
instantaneous. On a trotting quadruped that is wrong by several degrees of body
roll and pitch. A spinning LiDAR samples azimuth monotonically, so the azimuth
of a point *is* a clock: a point at angle phi past the start of the sweep was
measured at `phi / 2pi * scan_period`. That reconstruction is exact for an ideal
spinning sensor, which is what Gazebo simulates.

**Non-finite points.** Gazebo keeps the scan grid rectangular and writes inf/NaN
where a beam got no return — about half the points here. A real Velodyne driver
drops those, which is why nobody hits this on hardware, and KISS-ICP's
`PointCloud2ToEigen` (ros/src/Utils.hpp) copies every point without a finiteness
check. Feeding NaN into its voxel hash map produced registration jumps of tens
of metres per scan in this simulation.

    ros2 run go2_localization cloud_timestamper
    ros2 launch go2_localization lidar_odom.launch.py \
        cloud_topic:=/velodyne_points/points_t deskew:=true
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2

_DTYPE_TO_FIELD = {
    np.dtype(np.float32): PointField.FLOAT32,
    np.dtype(np.float64): PointField.FLOAT64,
    np.dtype(np.uint16): PointField.UINT16,
    np.dtype(np.uint32): PointField.UINT32,
    np.dtype(np.uint8): PointField.UINT8,
    np.dtype(np.int16): PointField.INT16,
    np.dtype(np.int32): PointField.INT32,
    np.dtype(np.int8): PointField.INT8,
}


class CloudTimestamper(Node):

    def __init__(self):
        super().__init__('cloud_timestamper')
        self.declare_parameter('input_topic', '/velodyne_points/points')
        self.declare_parameter('output_topic', '/velodyne_points/points_t')
        self.declare_parameter('field_name', 'time')
        # Relative to scan start ('start', Velodyne/KISS-ICP convention) or to the
        # message stamp ('end', where the last point is t=0 and earlier ones are
        # negative — what LIO-SAM's Velodyne driver produces).
        self.declare_parameter('reference', 'start')
        self.declare_parameter('scan_period', 0.1)
        self.declare_parameter('clockwise', True)
        # Gazebo marks no-return beams with inf/NaN and keeps them in the grid;
        # dropping them is what a real LiDAR driver does.
        self.declare_parameter('drop_invalid', True)
        # The real Go2's rt/utlidar/cloud_deskewed pads a fixed 10 000-point
        # buffer with exactly (0, 0, 0): measured on hardware, 10 000 of 10 436
        # points were padding. Those are finite, so the check above lets them
        # through, and a dense blob at the sensor origin wrecks scan matching the
        # same way the NaNs did (FINDINGS F14, F21).
        self.declare_parameter('min_radius', 0.05)   # m; 0 disables

        self.field_name = self.get_parameter('field_name').value
        self.reference = self.get_parameter('reference').value
        self.period = float(self.get_parameter('scan_period').value)
        self.clockwise = bool(self.get_parameter('clockwise').value)
        self.drop_invalid = bool(self.get_parameter('drop_invalid').value)
        self.min_radius = float(self.get_parameter('min_radius').value)

        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=5,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(
            PointCloud2, self.get_parameter('output_topic').value, qos)
        self.create_subscription(
            PointCloud2, self.get_parameter('input_topic').value, self.on_cloud, qos)
        self.n = 0
        self.dropped = 0
        self.kept = 0
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f"adding '{self.field_name}' (reference={self.reference}, "
            f"period={self.period}s) -> {self.get_parameter('output_topic').value}")

    def report(self):
        if self.n:
            total = self.kept + self.dropped
            self.get_logger().info(
                f'{self.n} clouds: {self.kept / self.n:.0f} points kept per cloud, '
                f'{100.0 * self.dropped / max(total, 1):.0f} % dropped as non-finite')

    def on_cloud(self, msg: PointCloud2):
        if any(f.name == self.field_name for f in msg.fields):
            self.pub.publish(msg)          # already has it, nothing to do
            return

        pts = point_cloud2.read_points(msg, skip_nans=False)
        if pts.size == 0:
            return

        if self.drop_invalid:
            valid = (np.isfinite(pts['x']) & np.isfinite(pts['y'])
                     & np.isfinite(pts['z']))
            if self.min_radius > 0.0:
                r2 = (pts['x'].astype(np.float64) ** 2
                      + pts['y'].astype(np.float64) ** 2
                      + pts['z'].astype(np.float64) ** 2)
                valid &= r2 > (self.min_radius ** 2)
            pts = pts[valid]
            self.dropped += int(valid.size - valid.sum())
            if pts.size == 0:
                return

        # Azimuth measured from the first point of the sweep, unwrapped into
        # [0, 2pi) in the direction the sensor turns.
        az = np.arctan2(pts['y'].astype(np.float64), pts['x'].astype(np.float64))
        delta = az[0] - az if self.clockwise else az - az[0]
        delta = np.mod(delta, 2.0 * np.pi)

        t = (delta / (2.0 * np.pi) * self.period).astype(np.float32)
        if self.reference == 'end':
            t -= np.float32(self.period)
        # Points with no return carry NaN coordinates; give them a valid time so
        # a consumer that keeps them does not propagate NaN into its motion model.
        t[~np.isfinite(t)] = np.float32(0.0)

        names = list(pts.dtype.names)
        out_dtype = np.dtype({
            'names': names + [self.field_name],
            'formats': [pts.dtype[n] for n in names] + [np.float32],
        })
        out = np.empty(pts.shape, dtype=out_dtype)
        for n in names:
            out[n] = pts[n]
        out[self.field_name] = t

        new = PointCloud2()
        new.header = msg.header
        # Dropping points destroys the scan grid, so publish unordered — which
        # is what every LiDAR odometry package expects anyway.
        new.height = 1 if self.drop_invalid else msg.height
        new.width = int(pts.size) if self.drop_invalid else msg.width
        new.is_bigendian = msg.is_bigendian
        new.is_dense = True if self.drop_invalid else msg.is_dense
        new.point_step = out_dtype.itemsize
        new.row_step = out_dtype.itemsize * new.width
        new.fields = [
            PointField(name=n, offset=out_dtype.fields[n][1], count=1,
                       datatype=_DTYPE_TO_FIELD[out_dtype.fields[n][0]])
            for n in out_dtype.names
        ]
        new.data = out.tobytes()
        self.pub.publish(new)
        self.n += 1
        self.kept += int(pts.size)


def main(args=None):
    rclpy.init(args=args)
    node = CloudTimestamper()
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
