#!/usr/bin/env python3
"""Relay /gps/fix -> /gps/fix_cov with a valid covariance, plus controlled degradation.

The Gazebo NavSat sensor emits a fix whose position_covariance is all zeros, which
leaves navsat_transform_node and the global EKF without any weighting information.
This node stamps the covariance that matches the noise actually present in the fix.

On top of that it can *add* noise and drop the signal, so the whole experiment
matrix (sigma sweep, GPS outage) runs without editing the SDF between runs:

  total_sigma = base_sigma (from SDF) + injected noise
  injected_sigma = sqrt(target_sigma^2 - base_sigma^2)
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import NavSatFix

# WGS84 meridian radius, good enough over the few hundred metres of a test run.
_METERS_PER_DEG_LAT = 111320.0


class GpsCovarianceRelay(Node):

    def __init__(self):
        super().__init__('gps_covariance_relay')

        # Noise already present in the fix, as declared in unitree_go2_gazebo.xacro.
        self.declare_parameter('base_horizontal_stddev', 0.5)
        self.declare_parameter('base_vertical_stddev', 0.8)
        # Noise we want the consumer to see. >= base means extra noise is injected.
        self.declare_parameter('horizontal_stddev', 0.5)
        self.declare_parameter('vertical_stddev', 0.8)
        # Deterministic replay of a run.
        self.declare_parameter('seed', 0)
        # Outage simulation (canyon / tree canopy).
        self.declare_parameter('dropout_enabled', False)
        self.declare_parameter('dropout_start', 30.0)      # s after first fix
        self.declare_parameter('dropout_duration', 10.0)   # s
        self.declare_parameter('dropout_period', 0.0)      # 0 => single outage
        self.declare_parameter('input_topic', '/gps/fix')
        self.declare_parameter('output_topic', '/gps/fix_cov')

        self.base_h = float(self.get_parameter('base_horizontal_stddev').value)
        self.base_v = float(self.get_parameter('base_vertical_stddev').value)
        self.target_h = float(self.get_parameter('horizontal_stddev').value)
        self.target_v = float(self.get_parameter('vertical_stddev').value)
        self.dropout_enabled = bool(self.get_parameter('dropout_enabled').value)
        self.dropout_start = float(self.get_parameter('dropout_start').value)
        self.dropout_duration = float(self.get_parameter('dropout_duration').value)
        self.dropout_period = float(self.get_parameter('dropout_period').value)

        self.inject_h = self._injected_stddev(self.target_h, self.base_h, 'horizontal')
        self.inject_v = self._injected_stddev(self.target_v, self.base_v, 'vertical')

        self.rng = np.random.default_rng(int(self.get_parameter('seed').value))
        self.cov = [self.target_h ** 2, 0.0, 0.0,
                    0.0, self.target_h ** 2, 0.0,
                    0.0, 0.0, self.target_v ** 2]

        self.t0 = None
        self.dropped = 0
        self.passed = 0

        # NavSat sensors are best-effort in most bridges; accept both.
        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        out_topic = self.get_parameter('output_topic').value
        in_topic = self.get_parameter('input_topic').value
        self.pub = self.create_publisher(NavSatFix, out_topic, qos)
        self.sub = self.create_subscription(NavSatFix, in_topic, self.cb, qos)

        self.get_logger().info(
            f'GPS relay {in_topic} -> {out_topic} | '
            f'sigma_h={self.target_h:.2f} m (injecting {self.inject_h:.2f} m), '
            f'sigma_v={self.target_v:.2f} m | '
            f'dropout={"on" if self.dropout_enabled else "off"}')

    def _injected_stddev(self, target, base, label):
        if target < base - 1e-9:
            self.get_logger().warning(
                f'{label} target stddev {target} m is below the {base} m already in the '
                f'simulated fix; noise cannot be removed, clamping to {base} m.')
            return 0.0
        return math.sqrt(max(target ** 2 - base ** 2, 0.0))

    def _in_dropout(self, stamp_s):
        if not self.dropout_enabled:
            return False
        elapsed = stamp_s - self.t0
        if elapsed < self.dropout_start:
            return False
        since = elapsed - self.dropout_start
        if self.dropout_period > 0.0:
            since = math.fmod(since, self.dropout_period)
        return since < self.dropout_duration

    def cb(self, msg):
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = stamp_s

        if self._in_dropout(stamp_s):
            self.dropped += 1
            if self.dropped % 10 == 1:
                self.get_logger().warning(
                    f'GPS outage active at t={stamp_s - self.t0:.1f} s '
                    f'({self.dropped} fixes withheld)')
            return

        if self.inject_h > 0.0:
            dn, de = self.rng.normal(0.0, self.inject_h, 2)
            cos_lat = max(math.cos(math.radians(msg.latitude)), 1e-6)
            msg.latitude += dn / _METERS_PER_DEG_LAT
            msg.longitude += de / (_METERS_PER_DEG_LAT * cos_lat)
        if self.inject_v > 0.0:
            msg.altitude += float(self.rng.normal(0.0, self.inject_v))

        msg.position_covariance = self.cov
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.pub.publish(msg)
        self.passed += 1


def main():
    rclpy.init()
    node = GpsCovarianceRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(
            f'relayed {node.passed} fixes, withheld {node.dropped}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
