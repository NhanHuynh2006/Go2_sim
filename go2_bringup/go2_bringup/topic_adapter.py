#!/usr/bin/env python3
"""Republish a backend's topics under the canonical names from interfaces.yaml.

    ros2 run go2_bringup topic_adapter --ros-args -p backend:=go2_ros2_sdk

Generic in the message type: it looks the type up from the config and relays
whatever comes in, so adding a backend never means writing code. Topics that a
backend does not have (empty string in the config) are skipped with a warning —
that is information, not an error: a stock Go2 really has no GPS.

cmd_vel goes the other way (canonical -> backend), because that is a command.
"""

import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

# Sensor streams are best-effort; commands and state must not be dropped.
BEST_EFFORT = {'lidar_points', 'depth_points', 'depth_image', 'color_image', 'imu'}
COMMAND_KEYS = {'cmd_vel'}


class TopicAdapter(Node):

    def __init__(self):
        super().__init__('topic_adapter')
        self.declare_parameter('backend', 'sim')
        self.declare_parameter('config', '')

        path = self.get_parameter('config').value or os.path.join(
            get_package_share_directory('go2_bringup'), 'config', 'interfaces.yaml')
        with open(path) as f:
            cfg = yaml.safe_load(f)

        backend = self.get_parameter('backend').value
        if backend not in cfg['backends']:
            raise SystemExit(
                f'unknown backend "{backend}"; available: {sorted(cfg["backends"])}')
        spec = cfg['backends'][backend]
        self.get_logger().info(f'backend {backend}: {spec.get("description", "")}')
        for note in spec.get('notes', []):
            self.get_logger().info(f'  note: {note}')

        self.pairs = []
        for key, canon in cfg['canonical'].items():
            source = spec['topics'].get(key, '')
            if not source:
                self.get_logger().warning(f'{backend} has no "{key}" — skipping')
                continue
            if source == canon['name']:
                continue                      # already canonical, nothing to do
            self._relay(key, canon['type'], source, canon['name'])

        if not self.pairs:
            self.get_logger().info('nothing to remap: this backend is already canonical')

    def _relay(self, key, type_name, source, canon):
        msg_type = get_message(type_name)
        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST, depth=10,
            reliability=(QoSReliabilityPolicy.BEST_EFFORT if key in BEST_EFFORT
                         else QoSReliabilityPolicy.RELIABLE))
        # Commands flow canonical -> backend, everything else backend -> canonical.
        src, dst = (canon, source) if key in COMMAND_KEYS else (source, canon)
        pub = self.create_publisher(msg_type, dst, qos)
        sub = self.create_subscription(msg_type, src, lambda m, p=pub: p.publish(m), qos)
        self.pairs.append((sub, pub))
        self.get_logger().info(f'{key}: {src} -> {dst} [{type_name}]')


def main():
    rclpy.init()
    try:
        node = TopicAdapter()
    except SystemExit as exc:
        print(exc)
        rclpy.shutdown()
        raise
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
