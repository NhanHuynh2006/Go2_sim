#!/usr/bin/env python3
"""LiDAR odometry for the Go2, at the rate of the leg odometry.

    ros2 run go2_localization lidar_odometry        # on the Orin

    lidar_odometry:  /go2/lidar/merged (10 Hz) ──▶ KISS-ICP ──▶ /go2/odom/lidar_scan (10 Hz)
    odom_carrier:    /go2/odom/lidar_scan + /go2/odom (legs, ~50 Hz) ──▶ /go2/odom/lio (~50 Hz)

Two processes, not one. KISS-ICP's Python binding holds the interpreter lock
for the whole registration (measured on the Orin: another thread in the same
process ran 11 times in 5 s instead of 250), so in one node the leg odometry
waited behind every scan and /go2/odom/lio came out at 26 Hz from 47 Hz of
input. The carrier does only arithmetic and keeps the full rate.

Why: on the 154 m yard walk of 2026-09-16 the Go2's own odometry drifted
1.9 deg/min in heading; KISS-ICP (Vizzo et al., RA-L 2023) on the OS1 + L1
cloud drifted 0.2 deg/min. Drift is what the map localiser has to take out, and
the old localiser lost the robot at the first corner chasing it.

The two are combined the way loosely coupled LiDAR odometry usually is: every
scan gives an absolute pose; between scans the leg odometry's *increment* since
that scan carries it forward, so the output keeps the leg odometry's rate and
smoothness and the LiDAR's long-term accuracy.

A scan whose motion disagrees with the legs by more than a step could explain
(0.5 m or 10 deg between two scans) is not believed: in an open space with
little structure ICP can slide, while the legs cannot suddenly be wrong by half
a metre. That step is taken from the legs instead, and the LiDAR estimator is
put back on it.
"""

import json
import math
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from go2_localization.lidar_core import LidarOdometry, orthonormal, pose_delta


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def cloud_xyz(msg):
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = raw[:(len(raw) // msg.point_step) * msg.point_step].reshape(-1, msg.point_step)
    off = {f.name: f.offset for f in msg.fields}
    pts = np.stack([rows[:, off[a]:off[a] + 4].copy().view(np.float32).ravel() for a in 'xyz'], 1)
    return pts[np.isfinite(pts).all(1)].astype(np.float64)


def odom_T(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = (p.x, p.y, p.z)
    return T


def quat_of(R):
    w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    x = math.copysign(math.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2.0, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2.0, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2.0, R[1, 0] - R[0, 1])
    return x, y, z, w


class LidarOdometryNode(Node):

    def __init__(self):
        super().__init__('lidar_odometry')
        p = self.declare_parameter
        p('cloud_topic', '/go2/lidar/merged')
        p('leg_odom_topic', '/go2/odom')
        p('output_topic', '/go2/odom/lidar_scan')
        p('max_iterations', 100)
        p('odom_frame', 'odom')
        p('base_frame', 'base_link')
        p('max_range', 30.0)
        p('voxel', 0.6)
        p('input_voxel', 0.15)
        p('threads', 3)
        p('max_disagreement_m', 0.5)
        p('max_disagreement_deg', 10.0)
        g = lambda k: self.get_parameter(k).value                  # noqa: E731
        self.odom_frame, self.base_frame = str(g('odom_frame')), str(g('base_frame'))
        self.max_dm, self.max_ddeg = float(g('max_disagreement_m')), float(g('max_disagreement_deg'))
        self.lio = LidarOdometry(max_range=float(g('max_range')), voxel=float(g('voxel')),
                                 input_voxel=float(g('input_voxel')), threads=int(g('threads')),
                                 max_iterations=int(g('max_iterations')))
        be = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(Odometry, str(g('output_topic')), 20)
        self.pub_status = self.create_publisher(String, '/go2/odom/lio/status', 1)
        self.legs = deque(maxlen=600)                 # (t, T_leg), ~10 s
        self.publishing = False
        self.T_lio_prev = None
        self.T_leg_prev = None
        self.stats = {'scans': 0, 'rejected': 0, 'ms': 0.0}
        self.create_subscription(Odometry, str(g('leg_odom_topic')), self.on_leg, be)
        self.create_subscription(PointCloud2, str(g('cloud_topic')), self.on_cloud,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(1.0, self.report)
        self.get_logger().info('KISS-ICP odometry on %s, carried between scans by %s -> %s'
                               % (g('cloud_topic'), g('leg_odom_topic'), g('output_topic')))

    def leg_at(self, t):
        if not self.legs:
            return None
        ts = [q[0] for q in self.legs]
        i = int(np.searchsorted(ts, t))
        if i <= 0:
            return self.legs[0][1]
        if i >= len(ts):
            return self.legs[-1][1] if t - ts[-1] < 0.2 else None
        a, b = self.legs[i - 1], self.legs[i]
        return a[1] if t - a[0] < b[0] - t else b[1]

    def on_cloud(self, msg):
        t = stamp_sec(msg.header.stamp)
        T_leg = self.leg_at(t)
        if T_leg is None:
            return
        pts = cloud_xyz(msg)
        if len(pts) < 100:
            return
        import time
        if self.lio.frames == 0:
            # Start the LiDAR frame level with gravity (the legs' roll and pitch,
            # no yaw), at the legs' height, so /go2/odom/lio is a gravity-aligned
            # frame like /go2/odom and not tilted by however the robot stood at
            # the first scan.
            start = T_leg.copy()
            yaw = math.atan2(T_leg[1, 0], T_leg[0, 0])
            c, s = math.cos(-yaw), math.sin(-yaw)
            start[:3, :3] = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]) @ T_leg[:3, :3]
            start[0, 3] = start[1, 3] = 0.0
            self.lio.icp.last_pose = orthonormal(start)
        t0 = time.monotonic()
        T_lio = self.lio.update(pts)
        self.stats['ms'] = 0.9 * self.stats['ms'] + 0.1 * 1e3 * (time.monotonic() - t0)
        self.stats['scans'] += 1
        if self.T_lio_prev is not None:
            lio_step = np.linalg.inv(self.T_lio_prev) @ T_lio
            leg_step = np.linalg.inv(self.T_leg_prev) @ T_leg
            dm, ddeg = pose_delta(lio_step, leg_step)
            if dm > self.max_dm or ddeg > self.max_ddeg:
                # trust the legs for this step and put the LiDAR estimator back on it
                T_lio = orthonormal(self.T_lio_prev @ leg_step)
                self.lio.icp.last_pose = T_lio.copy()
                self.lio.icp.last_delta = leg_step.copy()
                self.stats['rejected'] += 1
                self.get_logger().warning('LiDAR step disagreed with the legs by %.2f m %.1f deg: '
                                          'used the legs' % (dm, ddeg), throttle_duration_sec=5.0)
        self.T_lio_prev, self.T_leg_prev = T_lio, T_leg
        self.publishing = True
        out = Odometry()
        out.header.stamp = msg.header.stamp               # the scan's time: the carrier needs it
        out.header.frame_id, out.child_frame_id = self.odom_frame, self.base_frame
        self.fill_pose(out, T_lio)
        self.pub.publish(out)

    def on_leg(self, msg):
        self.legs.append((stamp_sec(msg.header.stamp), odom_T(msg)))

    @staticmethod
    def fill_pose(out, T):
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = T[:3, 3]
        qx, qy, qz, qw = quat_of(T[:3, :3])
        out.pose.pose.orientation.x, out.pose.pose.orientation.y = qx, qy
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = qz, qw

    def report(self):
        self.pub_status.publish(String(data=json.dumps({
            'scans': self.stats['scans'], 'rejected_steps': self.stats['rejected'],
            'ms_per_scan': round(self.stats['ms'], 1), 'publishing': self.publishing})))


class OdomCarrier(Node):
    """/go2/odom/lio at the legs' rate: last LiDAR pose + leg motion since that scan."""

    def __init__(self):
        super().__init__('odom_carrier')
        p = self.declare_parameter
        p('scan_topic', '/go2/odom/lidar_scan')
        p('leg_odom_topic', '/go2/odom')
        p('output_topic', '/go2/odom/lio')
        g = lambda k: self.get_parameter(k).value                  # noqa: E731
        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.legs = deque(maxlen=600)
        self.anchor = None
        self.pub = self.create_publisher(Odometry, str(g('output_topic')), 20)
        self.create_subscription(Odometry, str(g('leg_odom_topic')), self.on_leg, be)
        self.create_subscription(Odometry, str(g('scan_topic')), self.on_scan, 10)

    def on_scan(self, msg):
        t = stamp_sec(msg.header.stamp)
        if not self.legs:
            return
        ts = np.fromiter((q[0] for q in self.legs), float)
        i = int(np.argmin(np.abs(ts - t)))
        if abs(ts[i] - t) > 0.1:
            return
        self.anchor = (odom_T(msg), self.legs[i][1])

    def on_leg(self, msg):
        T_leg = odom_T(msg)
        self.legs.append((stamp_sec(msg.header.stamp), T_leg))
        if self.anchor is None:
            return
        T_scan, T_leg_scan = self.anchor
        T = orthonormal(T_scan @ np.linalg.inv(T_leg_scan) @ T_leg)
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id, out.child_frame_id = msg.header.frame_id or 'odom', 'base_link'
        LidarOdometryNode.fill_pose(out, T)
        out.twist = msg.twist                          # body-frame rates: the legs measure them best
        out.pose.covariance = msg.pose.covariance
        self.pub.publish(out)


def main_carrier(args=None):
    rclpy.init(args=args)
    node = OdomCarrier()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = LidarOdometryNode()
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
