#!/usr/bin/env python3
"""The last thing between a voice command and the legs.

    /voice/cmd (Twist) --+
                         +--> [caps | watchdog | obstacle veto] --> /cmd_vel
    /velodyne_points/points, /d455/points, /scan --+

Four independent guards, each of which can only ever *reduce* motion:

1. velocity caps — hard clamp below the gait limits in
   unitree_go2_sim/config/gait/gait.yaml (0.3 / 0.25 / 0.5), so a command that is
   safe here stays safe when it is ported to the real Go2;
2. watchdog — a command older than command_timeout is dropped. A crashed parser
   or a lost network link must not leave the robot walking;
3. obstacle veto — motion towards an obstacle inside stop_distance is zeroed, and
   scaled down linearly inside slow_distance;
4. acceleration limit — no instantaneous velocity steps into the gait controller.

Status is published on /voice/safety_status so a test can assert *why* something
was blocked, not just that the robot stopped.
"""

import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String


class SafetyLayer(Node):

    def __init__(self):
        super().__init__('safety_layer')
        self.declare_parameter('input_topic', '/voice/cmd')
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('cloud_topics', ['/velodyne_points/points'])
        self.declare_parameter('scan_topic', '')          # '' disables the scan input
        # Gait limits are 0.3 / 0.25 / 0.5 — stay under them.
        self.declare_parameter('max_vx', 0.2)
        self.declare_parameter('max_vy', 0.15)
        self.declare_parameter('max_wz', 0.35)
        self.declare_parameter('max_accel', 0.5)          # m/s^2 and rad/s^2
        self.declare_parameter('command_timeout', 0.7)    # s
        self.declare_parameter('stop_distance', 0.6)      # m — hard veto
        self.declare_parameter('slow_distance', 1.2)      # m — linear slow-down
        self.declare_parameter('sector_half_angle', 0.52) # rad (~30 deg)
        self.declare_parameter('min_obstacle_height', -0.15)  # m, cloud frame
        self.declare_parameter('max_obstacle_height', 0.6)
        self.declare_parameter('obstacle_timeout', 1.0)   # s without data => veto
        self.declare_parameter('require_obstacle_data', True)
        self.declare_parameter('rate', 20.0)

        p = self.get_parameter
        self.max_vx = float(p('max_vx').value)
        self.max_vy = float(p('max_vy').value)
        self.max_wz = float(p('max_wz').value)
        self.max_accel = float(p('max_accel').value)
        self.cmd_timeout = float(p('command_timeout').value)
        self.stop_d = float(p('stop_distance').value)
        self.slow_d = float(p('slow_distance').value)
        self.half_angle = float(p('sector_half_angle').value)
        self.min_h = float(p('min_obstacle_height').value)
        self.max_h = float(p('max_obstacle_height').value)
        self.obstacle_timeout = float(p('obstacle_timeout').value)
        self.require_data = bool(p('require_obstacle_data').value)

        # Nearest obstacle distance per direction.
        self.ranges = {'front': math.inf, 'back': math.inf,
                       'left': math.inf, 'right': math.inf}
        self.obstacle_stamp = -1e9
        self.cmd = Twist()
        self.cmd_stamp = -1e9
        self.last_out = Twist()
        self.last_tick = None

        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=5,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        for topic in p('cloud_topics').value:
            if topic:
                self.create_subscription(PointCloud2, topic, self.cloud_cb, qos)
        if p('scan_topic').value:
            self.create_subscription(LaserScan, p('scan_topic').value, self.scan_cb, qos)

        self.create_subscription(Twist, p('input_topic').value, self.cmd_cb, 10)
        self.pub = self.create_publisher(Twist, p('output_topic').value, 10)
        self.status_pub = self.create_publisher(String, '/voice/safety_status', 10)
        self.create_timer(1.0 / float(p('rate').value), self.tick)

        self.get_logger().info(
            f'safety layer: caps vx<={self.max_vx} vy<={self.max_vy} wz<={self.max_wz}, '
            f'stop at {self.stop_d} m, slow from {self.slow_d} m')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cmd_cb(self, msg):
        self.cmd = msg
        self.cmd_stamp = self.now()

    def _update_ranges(self, x, y, z=None):
        if z is not None:
            keep = (z > self.min_h) & (z < self.max_h)
            x, y = x[keep], y[keep]
        if not len(x):
            return
        r = np.hypot(x, y)
        keep = r > 0.15                       # ignore returns off the robot itself
        x, y, r = x[keep], y[keep], r[keep]
        if not len(r):
            return
        ang = np.arctan2(y, x)

        def nearest(mask):
            return float(r[mask].min()) if mask.any() else math.inf

        self.ranges = {
            'front': nearest(np.abs(ang) < self.half_angle),
            'back': nearest(np.abs(np.abs(ang) - math.pi) < self.half_angle),
            'left': nearest(np.abs(ang - math.pi / 2) < self.half_angle),
            'right': nearest(np.abs(ang + math.pi / 2) < self.half_angle),
        }
        self.obstacle_stamp = self.now()

    def cloud_cb(self, msg):
        # read_points_numpy() refuses clouds whose fields have mixed dtypes, and
        # the Velodyne cloud has a uint16 "ring" next to the float32 xyz — so read
        # the structured array and take the three columns we need.
        pts = point_cloud2.read_points(
            msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if len(pts):
            self._update_ranges(pts['x'], pts['y'], pts['z'])

    def scan_cb(self, msg):
        r = np.asarray(msg.ranges, dtype=np.float32)
        ang = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        keep = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
        self._update_ranges(r[keep] * np.cos(ang[keep]), r[keep] * np.sin(ang[keep]))

    def _gate(self, value, distance, reasons, label):
        """Scale one velocity component by how close the obstacle in its path is."""
        if value == 0.0 or not math.isfinite(distance):
            return value
        if distance <= self.stop_d:
            reasons.append(f'{label} blocked: obstacle at {distance:.2f} m')
            return 0.0
        if distance < self.slow_d:
            scale = (distance - self.stop_d) / (self.slow_d - self.stop_d)
            reasons.append(f'{label} slowed to {scale:.0%}: obstacle at {distance:.2f} m')
            return value * scale
        return value

    def tick(self):
        now = self.now()
        dt = 0.05 if self.last_tick is None else max(now - self.last_tick, 1e-3)
        self.last_tick = now
        reasons = []

        out = Twist()
        if now - self.cmd_stamp > self.cmd_timeout:
            if self.cmd_stamp > 0:
                reasons.append('command timed out')
        else:
            out.linear.x = max(-self.max_vx, min(self.max_vx, self.cmd.linear.x))
            out.linear.y = max(-self.max_vy, min(self.max_vy, self.cmd.linear.y))
            out.angular.z = max(-self.max_wz, min(self.max_wz, self.cmd.angular.z))
            if (abs(self.cmd.linear.x) > self.max_vx or abs(self.cmd.linear.y) > self.max_vy
                    or abs(self.cmd.angular.z) > self.max_wz):
                reasons.append('velocity clamped to configured caps')

        stale = (now - self.obstacle_stamp) > self.obstacle_timeout
        if stale and self.require_data:
            if out.linear.x or out.linear.y:
                reasons.append('no obstacle data — translation vetoed')
            out.linear.x = 0.0
            out.linear.y = 0.0
        elif not stale:
            if out.linear.x > 0:
                out.linear.x = self._gate(out.linear.x, self.ranges['front'],
                                          reasons, 'forward')
            elif out.linear.x < 0:
                out.linear.x = self._gate(out.linear.x, self.ranges['back'],
                                          reasons, 'reverse')
            if out.linear.y > 0:
                out.linear.y = self._gate(out.linear.y, self.ranges['left'],
                                          reasons, 'left')
            elif out.linear.y < 0:
                out.linear.y = self._gate(out.linear.y, self.ranges['right'],
                                          reasons, 'right')

        # Acceleration limiting, so a veto releases smoothly instead of lurching.
        step = self.max_accel * dt
        for axis in ('linear.x', 'linear.y', 'angular.z'):
            obj, attr = axis.split('.')
            prev = getattr(getattr(self.last_out, obj), attr)
            want = getattr(getattr(out, obj), attr)
            setattr(getattr(out, obj), attr,
                    prev + max(-step, min(step, want - prev)))

        self.pub.publish(out)
        self.last_out = out
        self.status_pub.publish(String(data=json.dumps({
            'vx': out.linear.x, 'vy': out.linear.y, 'wz': out.angular.z,
            'ranges': {k: (None if math.isinf(v) else round(v, 3))
                       for k, v in self.ranges.items()},
            'obstacle_data_age': round(now - self.obstacle_stamp, 3)
                                 if self.obstacle_stamp > 0 else None,
            'reasons': reasons,
        })))


def main():
    rclpy.init()
    node = SafetyLayer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
