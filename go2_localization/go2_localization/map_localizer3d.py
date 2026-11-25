#!/usr/bin/env python3
"""Hold the Go2 on a prior 3-D map: scan-to-map ICP, checked, with a health flag.

    ros2 run go2_localization map_localizer3d --ros-args -p map_pcd:=$HOME/go2_maps/yard.pcd

Same contract as map_localizer (the 2-D one it replaces), so the tour driver
and the twin need no change:

* ``/go2/localization/map_odom`` -- nav_msgs/Odometry, frame map, child odom.
  ``pose.covariance[0]`` is the variance the driver gates on: small while the
  scans land on the map, 1.0 once they have stopped doing so -- the driver
  then stands still instead of walking on a guess.
* ``/go2/localization/status`` -- one line of text for humans.
* ``/initialpose`` -- a 2D Pose Estimate from RViz starts a search there.

Why a new localiser. The 2-D one matched a slice of the cloud between knee and
head height, twice a second, against a floor plan, and let each update move the
estimate only a little. On the yard (2026-09-16) it lost the robot at the first
corner and could not get it back. This one registers the whole 3-D scan (the
last few, stacked) against the 3-D survey map with KISS-ICP's registration, the
approach of map-based LiDAR localisers generally. On the recorded 154 m yard
walk, replayed: median error 8 cm, 95 % under 25 cm, never unhealthy -- also
with a crowd cut out of every scan for a minute, and when started 1.5 m and
25 deg off (tools/eval/eval_map_localizer.py).
"""

import array
import json
import math
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String

from go2_localization.lidar_core import MapLocalizer, orthonormal, rot_z
from go2_localization.lidar_odometry import cloud_xyz, odom_T, stamp_sec
from go2_localization.map_localizer import find_floor, read_pcd


def planar(T):
    """x, y, yaw of a 4x4 pose."""
    return float(T[0, 3]), float(T[1, 3]), math.atan2(T[1, 0], T[0, 0])


class MapLocalizer3D(Node):

    def __init__(self):
        super().__init__('map_localizer')
        p = self.declare_parameter
        path = p('map_pcd', '').value
        if not path:
            raise SystemExit('map_localizer3d needs -p map_pcd:=<map>.pcd')
        self.map_frame = p('map_frame', 'map').value
        self.odom_frame = p('odom_frame', 'odom').value
        cloud_topic = p('cloud_topic', '/go2/lidar/merged').value
        odom_topic = p('odom_topic', '/go2/odom/lio').value
        self.rate = float(p('rate', 4.0).value)
        init = (p('init_x', 0.0).value, p('init_y', 0.0).value, p('init_yaw', 0.0).value)
        self.map_cloud_points = int(p('map_cloud_points', 400000).value)

        t0 = time.monotonic()
        xyz = read_pcd(path)
        self.floor_z = find_floor(xyz[:, 2])
        self.loc = MapLocalizer(xyz, max_range=float(p('max_range', 15.0).value),
                                min_inliers=float(p('min_inliers', 0.55).value),
                                threads=int(p('threads', 3).value))
        self.get_logger().info('%s: %d points, floor %+.2f m, loaded in %.1f s'
                               % (path, len(xyz), self.floor_z, time.monotonic() - t0))
        self.map_xyz = xyz if len(xyz) <= self.map_cloud_points else xyz[
            np.random.default_rng(0).choice(len(xyz), self.map_cloud_points, replace=False)]
        self.map_extent = (xyz[:, :2].min(0), xyz[:, :2].max(0))

        self.odom = deque(maxlen=400)                        # (t, T_odom_base)
        self.pending = deque(maxlen=4)                       # (T_odom_base, scan) not yet used
        self.pending_init = init
        self.init_window = (float(p('init_search_xy', 2.0).value), 30.0)
        self.score = 0.0
        self.last_text = ''
        self.last_attempt = 0.0
        self.retry_every = float(p('init_retry', 5.0).value)

        be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, odom_topic, self.on_odom,
                                 QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(PointCloud2, cloud_topic, self.on_cloud, be)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 1)
        self.pub = self.create_publisher(Odometry, '/go2/localization/map_odom', 10)
        self.pub_status = self.create_publisher(String, '/go2/localization/status', 10)
        self.pub_health = self.create_publisher(String, '/go2/localization/health', 1)
        self.pub_map3d = self.create_publisher(PointCloud2, '/go2/map/points', latched)
        self.pub_map3d.publish(self.cloud_msg(self.map_xyz))
        self.create_timer(1.0 / self.rate, self.update)

    # -- inputs --------------------------------------------------------------
    def on_odom(self, msg):
        self.odom.append((stamp_sec(msg.header.stamp), odom_T(msg)))

    def odom_at(self, t):
        if not self.odom:
            return None
        ts = np.fromiter((q[0] for q in self.odom), float)
        i = int(np.argmin(np.abs(ts - t)))
        return self.odom[i][1] if abs(ts[i] - t) < 0.15 else None

    def on_cloud(self, msg):
        T = self.odom_at(stamp_sec(msg.header.stamp))
        if T is None:
            return
        pts = cloud_xyz(msg)
        r = np.hypot(pts[:, 0], pts[:, 1])
        self.pending.append((T, pts[(r > 0.4) & (r < self.loc.max_range)]))

    def on_initialpose(self, msg):
        pp = msg.pose.pose
        q = pp.orientation
        self.pending_init = (pp.position.x, pp.position.y,
                             math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.status('initial pose from RViz: (%.2f, %.2f) %.0f deg'
                    % (self.pending_init[0], self.pending_init[1], math.degrees(self.pending_init[2])))

    # -- the loop ------------------------------------------------------------
    def update(self):
        if not self.pending:
            self.status('waiting for %s and odometry' % 'the merged cloud')
            return
        # every queued scan but the newest goes straight onto the stack; the
        # newest is the one this update registers
        while len(self.pending) > 1:
            self.loc.stack.append(self.pending.popleft())
        T_odom, scan = self.pending.popleft()

        if self.pending_init is not None:
            self.loc.stack.append((T_odom, scan))
            # an attempt is ~175 registrations (about 20 s of CPU on the Orin);
            # retrying back to back while the robot is still being carried to
            # its start pinned a core and pushed the load average past 11
            if len(self.loc.stack) >= 3 and time.monotonic() - self.last_attempt > self.retry_every:
                self.try_initialise(T_odom)
                self.last_attempt = time.monotonic()
            self.publish()
            return

        applied = self.loc.update(scan, T_odom)
        last = self.loc.last
        self.score = last.get('fitness', 0.0) if self.loc.healthy else 0.0
        if applied:
            self.status('tracking: fitness %.2f, corrected %.2f m %.1f deg'
                        % (last['fitness'], last['step_m'], last['step_deg']))
        else:
            self.status('scan rejected (fitness %.2f, would move %.2f m %.1f deg), %d in a row%s'
                        % (last.get('fitness', 0), last.get('step_m', 0), last.get('step_deg', 0),
                           self.loc.failures, '' if self.loc.healthy else ' - LOST'))
            if not self.loc.healthy and self.loc.failures >= 2 * self.loc.unhealthy_after:
                x, y, yaw = planar(self.loc.pose(T_odom))
                self.pending_init = (x, y, yaw)           # search again around the last estimate
        self.publish()

    def try_initialise(self, T_odom):
        x, y, yaw = self.pending_init
        guess = np.eye(4)
        guess[:3, :3] = rot_z(yaw)[:3, :3] @ rot_z(-math.atan2(T_odom[1, 0], T_odom[0, 0]))[:3, :3] \
            @ T_odom[:3, :3]
        guess[:3, 3] = (x, y, T_odom[2, 3])
        t0 = time.monotonic()
        # Around the guess only. A blind search of the whole map was tried and
        # is not safe to act on: replayed on the yard walk it found the right
        # place from 1 of 4 starts, and put yard scans onto a different
        # building's map with every check passed (tools/eval/eval_global_search.py).
        # Field robots start from a known pose or an operator's estimate; so
        # does this one -- the survey's start by default, or RViz's 2D Pose
        # Estimate.
        ok = self.loc.initialise(orthonormal(guess), T_odom, xy_window=self.init_window[0],
                                 yaw_window_deg=self.init_window[1])
        dt = time.monotonic() - t0
        if ok:
            self.pending_init = None
            self.score = self.loc.last.get('fitness', 0.0)
            mx, my, myaw = planar(self.loc.pose(T_odom))
            self.status('localised at (%.2f, %.2f) %.0f deg, fitness %.2f, in %.1f s'
                        % (mx, my, math.degrees(myaw), self.score, dt))
        else:
            self.score = 0.0
            self.status('not localised near (%.1f, %.1f): best fitness %.2f, coverage %.2f. Put the '
                        'robot where the survey started, or give a 2D Pose Estimate in RViz'
                        % (x, y, self.loc.last.get('fitness', 0.0), self.loc.last.get('coverage', 0.0)))

    # -- outputs ---------------------------------------------------------------
    def publish(self):
        if self.loc.T_map_odom is None:
            return
        x, y, yaw = planar(self.loc.T_map_odom)
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = self.map_frame, self.odom_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.position.z = float(self.loc.T_map_odom[2, 3])
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        var = 1.0 if not self.loc.healthy else max(1e-4, (1.0 - min(1.0, self.score)) ** 2)
        for i in (0, 7, 35):
            msg.pose.covariance[i] = var
        self.pub.publish(msg)
        self.pub_health.publish(String(data=json.dumps({
            'healthy': self.loc.healthy, 'fitness': round(self.score, 3),
            'failures': self.loc.failures, **{k: (round(v, 3) if isinstance(v, float) else v)
                                              for k, v in self.loc.last.items()}})))

    def status(self, text):
        kind = text.split(':')[0].split('(')[0]
        if kind != self.last_text or int(time.monotonic()) % 5 == 0:
            self.get_logger().info(text, throttle_duration_sec=2.0)
            self.last_text = kind
        self.pub_status.publish(String(data=text))

    def cloud_msg(self, xyz):
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.height, msg.width = 1, len(xyz)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        msg.is_bigendian, msg.is_dense = False, True
        msg.point_step, msg.row_step = 12, 12 * len(xyz)
        msg.data = array.array('B', np.asarray(xyz, np.float32).tobytes())
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = MapLocalizer3D()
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
