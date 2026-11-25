#!/usr/bin/env python3
"""Log ground truth and every pose estimate to one CSV (+ TUM files for evo).

Every estimate is sampled on the ground-truth clock, so all sources land on the
same time base and the CSV can be read row-wise without interpolation.

Outputs, under <output_dir>/<run_name>/:
    traj.csv        t, gt_x, gt_y, gt_yaw, <src>_x, <src>_y, <src>_yaw, <src>_age ...
    gt.tum          timestamp tx ty tz qx qy qz qw
    <src>.tum       same, one file per source (evo_ape / evo_traj eat these)
    meta.json       run parameters, message counts, duration
"""

import json
import math
import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class TrajLogger(Node):

    def __init__(self):
        super().__init__('traj_logger')

        self.declare_parameter('reference_topic', '/ground_truth/odom')
        # "label:topic" pairs — nav_msgs/Odometry only.
        self.declare_parameter('sources', [
            'ekf:/odometry/global',
            'legodom:/odom',
            'gps:/odometry/gps',
        ])
        self.declare_parameter('output_dir', os.path.expanduser('~/go2_experiments'))
        self.declare_parameter('run_name', '')
        self.declare_parameter('rate', 20.0)          # Hz, decimation of ground truth
        self.declare_parameter('max_age', 1.0)        # s, older estimates log as NaN
        self.declare_parameter('duration', 0.0)       # s, 0 = until shutdown
        # Start the clock when the robot actually moves, not when this node
        # starts. Logging usually begins before the driver does, and a window
        # that opens on a stationary robot reports a drift of several thousand
        # percent of a path length that is mostly noise.
        self.declare_parameter('start_on_motion', False)
        self.declare_parameter('motion_threshold', 0.05)   # m

        self.period = 1.0 / max(float(self.get_parameter('rate').value), 1e-3)
        self.max_age = float(self.get_parameter('max_age').value)
        self.duration = float(self.get_parameter('duration').value)
        self.start_on_motion = bool(self.get_parameter('start_on_motion').value)
        self.motion_threshold = float(self.get_parameter('motion_threshold').value)
        self.origin = None
        self.moving = not self.start_on_motion

        run_name = self.get_parameter('run_name').value or time.strftime('run_%Y%m%d_%H%M%S')
        self.run_dir = os.path.join(
            os.path.expanduser(self.get_parameter('output_dir').value), run_name)
        os.makedirs(self.run_dir, exist_ok=True)

        self.labels = []
        self.topics = {}
        self.latest = {}     # label -> (t, x, y, z, qx, qy, qz, qw, yaw)
        self.counts = {}
        self.tum = {}
        for spec in self.get_parameter('sources').value:
            label, _, topic = spec.partition(':')
            if not topic:
                self.get_logger().warning(f'ignoring malformed source "{spec}"')
                continue
            self.labels.append(label)
            self.topics[label] = topic
            self.latest[label] = None
            self.counts[label] = 0
            self.tum[label] = open(os.path.join(self.run_dir, f'{label}.tum'), 'w')

        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=50,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        self.subs = [
            self.create_subscription(
                Odometry, topic, self._make_cb(label), qos)
            for label, topic in self.topics.items()
        ]

        header = ['t', 'gt_x', 'gt_y', 'gt_z', 'gt_yaw']
        for label in self.labels:
            header += [f'{label}_x', f'{label}_y', f'{label}_yaw', f'{label}_age']
        self.csv = open(os.path.join(self.run_dir, 'traj.csv'), 'w')
        self.csv.write(','.join(header) + '\n')
        self.tum_gt = open(os.path.join(self.run_dir, 'gt.tum'), 'w')

        self.rows = 0
        self.gt_count = 0
        self.t_first = None
        self.t_last = None
        self.next_log = None
        self.ref_sub = self.create_subscription(
            Odometry, self.get_parameter('reference_topic').value, self.ref_cb, qos)

        self.get_logger().info(
            f'logging {len(self.labels)} sources at {1.0 / self.period:.0f} Hz -> {self.run_dir}')

    def _make_cb(self, label):
        def cb(msg):
            q = msg.pose.pose.orientation
            p = msg.pose.pose.position
            self.latest[label] = (stamp_s(msg), p.x, p.y, p.z,
                                  q.x, q.y, q.z, q.w, yaw_from_quat(q))
            self.counts[label] += 1
            self.tum[label].write(
                f'{stamp_s(msg):.6f} {p.x:.6f} {p.y:.6f} {p.z:.6f} '
                f'{q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}\n')
        return cb

    def ref_cb(self, msg):
        t = stamp_s(msg)
        p = msg.pose.pose.position
        if not self.moving:
            if self.origin is None:
                self.origin = (p.x, p.y)
                self.get_logger().info(
                    f'waiting for the robot to move {self.motion_threshold:.2f} m '
                    'before starting the clock')
                return
            if math.hypot(p.x - self.origin[0], p.y - self.origin[1]) < self.motion_threshold:
                return
            self.moving = True
            self.get_logger().info('robot moved, logging starts now')
        self.gt_count += 1
        if self.t_first is None:
            self.t_first = t
            self.next_log = t
        self.t_last = t

        if self.duration > 0.0 and (t - self.t_first) > self.duration:
            self.get_logger().info(f'reached duration {self.duration:.0f} s, shutting down')
            self.close()
            raise SystemExit
        if t < self.next_log:
            return
        self.next_log = max(self.next_log + self.period, t)

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.tum_gt.write(
            f'{t:.6f} {p.x:.6f} {p.y:.6f} {p.z:.6f} '
            f'{q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}\n')

        row = [f'{t:.6f}', f'{p.x:.6f}', f'{p.y:.6f}', f'{p.z:.6f}',
               f'{yaw_from_quat(q):.6f}']
        for label in self.labels:
            s = self.latest[label]
            if s is None or (t - s[0]) > self.max_age:
                row += ['nan', 'nan', 'nan', 'nan']
            else:
                row += [f'{s[1]:.6f}', f'{s[2]:.6f}', f'{s[8]:.6f}', f'{t - s[0]:.3f}']
        self.csv.write(','.join(row) + '\n')
        self.rows += 1
        if self.rows % 200 == 0:
            self.csv.flush()

    def close(self):
        meta = {
            'run_dir': self.run_dir,
            'rows': self.rows,
            'ground_truth_msgs': self.gt_count,
            'duration_s': (self.t_last - self.t_first) if self.t_first else 0.0,
            'sources': self.topics,
            'source_msgs': self.counts,
            'rate_hz': 1.0 / self.period,
        }
        with open(os.path.join(self.run_dir, 'meta.json'), 'w') as f:
            json.dump(meta, f, indent=2)
        self.csv.flush()
        self.csv.close()
        self.tum_gt.close()
        for f in self.tum.values():
            f.close()
        self.get_logger().info(
            f'wrote {self.rows} rows to {self.run_dir} '
            f'({", ".join(f"{k}={v}" for k, v in self.counts.items())})')


def main():
    rclpy.init()
    node = TrajLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            node.close()
        except ValueError:      # already closed
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
