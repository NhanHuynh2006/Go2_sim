"""Score a SLAM stack that publishes its estimate through TF, against ground truth.

`traj_logger` scores estimates published as `nav_msgs/Odometry`. slam_toolbox
publishes nothing of the sort: its answer is the `map -> odom` correction, and
the robot's pose is whatever `map -> base_link` composes to. This node samples
that transform next to `/gazebo/odom` and reports ATE, yaw error and drift.

    ros2 run go2_localization slam_eval --ros-args -p use_sim_time:=true \\
        -p duration:=140.0 -p save_path:=/tmp/slam_eval.csv

One subtlety that produces nonsense if ignored: slam_toolbox puts its map origin
at the robot's pose when SLAM *started*, not at the world origin. Unless the
robot happened to be at the origin facing +x at that moment, the two frames
differ by a fixed rigid transform, and scoring without removing it reports that
offset rather than the SLAM error. `align: first_pose` (the default) fits that
transform on the first sample and removes it; `align: none` scores raw.
"""

import csv
import math
import os

import numpy as np
import rclpy
from nav_msgs.msg import Odometry, OccupancyGrid
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile)
from tf2_ros import Buffer, TransformListener


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2))


class SlamEval(Node):

    def __init__(self):
        super().__init__('slam_eval')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('truth_topic', '/gazebo/odom')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('rate', 10.0)
        self.declare_parameter('duration', 120.0)
        self.declare_parameter('align', 'first_pose')     # or 'none'
        self.declare_parameter('save_path', '')

        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.align = self.get_parameter('align').value
        self.duration = float(self.get_parameter('duration').value)
        self.save_path = os.path.expanduser(self.get_parameter('save_path').value or '')

        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)
        self.truth = None
        self.map_msg = None
        self.rows = []
        self.t0 = None

        self.create_subscription(Odometry, self.get_parameter('truth_topic').value,
                                 self.on_truth, 10)
        self.create_subscription(
            OccupancyGrid, self.get_parameter('map_topic').value, self.on_map,
            QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                       durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.tick)
        self.get_logger().info(
            f'scoring {self.map_frame} -> {self.base_frame} for {self.duration:.0f} s')

    def on_truth(self, msg):
        self.truth = msg

    def on_map(self, msg):
        self.map_msg = msg

    def tick(self):
        if self.truth is None:
            return
        now = self.get_clock().now()
        if self.t0 is None:
            self.t0 = now
        elapsed = (now - self.t0).nanoseconds * 1e-9
        if elapsed > self.duration:
            self.report()
            rclpy.shutdown()
            return
        try:
            tf = self.buf.lookup_transform(self.map_frame, self.base_frame,
                                           rclpy.time.Time())
        except Exception:
            return
        p, q = tf.transform.translation, tf.transform.rotation
        gp, gq = self.truth.pose.pose.position, self.truth.pose.pose.orientation
        self.rows.append([elapsed, gp.x, gp.y, yaw_of(gq), p.x, p.y, yaw_of(q)])

    def report(self):
        a = np.array(self.rows)
        if len(a) < 10:
            self.get_logger().warning(f'only {len(a)} samples, nothing to report')
            return
        est = a[:, 4:7].copy()
        if self.align == 'first_pose':
            dyaw = wrap(a[0, 3] - a[0, 6])
            c, s = math.cos(dyaw), math.sin(dyaw)
            rx = c * a[:, 4] - s * a[:, 5]
            ry = s * a[:, 4] + c * a[:, 5]
            est[:, 0] = rx + (a[0, 1] - (c * a[0, 4] - s * a[0, 5]))
            est[:, 1] = ry + (a[0, 2] - (s * a[0, 4] + c * a[0, 5]))
            est[:, 2] = wrap(a[:, 6] + dyaw)

        err = np.hypot(est[:, 0] - a[:, 1], est[:, 1] - a[:, 2])
        yaw_err = np.degrees(np.abs(wrap(est[:, 2] - a[:, 3])))
        path = float(np.sum(np.hypot(np.diff(a[:, 1]), np.diff(a[:, 2]))))
        ate = float(np.sqrt((err ** 2).mean()))

        lines = [
            '',
            f'samples {len(a)} over {a[-1, 0]:.0f} s, ground-truth path {path:.2f} m',
            f'  ATE RMSE  {ate:.3f} m   max {err.max():.3f} m',
            f'  yaw RMSE  {np.sqrt((yaw_err ** 2).mean()):.2f} deg   max {yaw_err.max():.2f} deg',
            f'  drift     {100.0 * ate / max(path, 1e-6):.2f} % of path',
        ]
        if self.map_msg is not None:
            g = np.array(self.map_msg.data)
            info = self.map_msg.info
            res = info.resolution
            lines += [
                f'  map       {info.width}x{info.height} @ {res:.2f} m '
                f'({info.width * res:.0f} x {info.height * res:.0f} m)',
                f'            occupied {100.0 * (g == 100).mean():.2f} %, '
                f'free {100.0 * (g == 0).mean():.1f} %, '
                f'mapped {(g >= 0).sum() * res * res:.0f} m2',
            ]
        else:
            lines.append('  map       NOT RECEIVED')
        self.get_logger().info('\n'.join(lines))

        if self.save_path:
            with open(self.save_path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t', 'gt_x', 'gt_y', 'gt_yaw', 'slam_x', 'slam_y', 'slam_yaw'])
                w.writerows(a.tolist())
            self.get_logger().info(f'wrote {self.save_path}')


def main(args=None):
    rclpy.init(args=args)
    node = SlamEval()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.report()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
