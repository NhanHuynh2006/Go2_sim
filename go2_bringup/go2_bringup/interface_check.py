#!/usr/bin/env python3
"""Does this robot — simulated or real — satisfy the canonical interface?

    ros2 run go2_bringup interface_check                 # against whatever is running
    ros2 run go2_bringup interface_check -- --seconds 15

Checks each canonical topic for existence, message type and actual rate, plus the
canonical TF frames. Run it on the sim and on the robot and diff the two reports:
that difference is the sim-to-real gap in interface terms, before any behaviour is
compared.
"""

import argparse
import os
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformListener

GREEN, RED, YELLOW, RESET = '\033[92m', '\033[91m', '\033[93m', '\033[0m'


class InterfaceCheck(Node):

    def __init__(self, cfg, seconds):
        super().__init__('interface_check')
        self.cfg = cfg
        self.seconds = seconds
        self.counts = {}
        self.subs = []
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=10,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        for key, canon in cfg['canonical'].items():
            self.counts[key] = 0
            try:
                msg_type = get_message(canon['type'])
            except (ImportError, AttributeError, ValueError) as exc:
                self.get_logger().error(f'{key}: unknown type {canon["type"]} ({exc})')
                continue
            self.subs.append(self.create_subscription(
                msg_type, canon['name'], self._make_cb(key), qos))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _make_cb(self, key):
        def cb(_msg):
            self.counts[key] += 1
        return cb

    def report(self):
        canon = self.cfg['canonical']
        available = dict(self.get_topic_names_and_types())
        problems = 0

        print('\n===== canonical interface =====')
        print(f'{"key":14s} {"topic":30s} {"rate":>9s}  status')
        for key, spec in canon.items():
            name, want = spec['name'], spec['type']
            rate = self.counts[key] / self.seconds
            types = available.get(name, [])
            if not types:
                status, colour = 'MISSING', RED
                problems += 1
            elif want not in types:
                status, colour = f'TYPE {types[0]} != {want}', RED
                problems += 1
            elif rate <= 0.0:
                status, colour = 'advertised but silent', YELLOW
            else:
                status, colour = 'ok', GREEN
            print(f'{key:14s} {name:30s} {rate:8.1f}Hz  {colour}{status}{RESET}')

        print('\n===== frames =====')
        base = self.cfg['frames']['base']
        for label, frame in self.cfg['frames'].items():
            if frame == base:
                continue
            try:
                self.tf_buffer.lookup_transform(base, frame, rclpy.time.Time())
                print(f'{label:16s} {frame:36s} {GREEN}ok{RESET}')
            except Exception as exc:                      # noqa: BLE001
                short = str(exc).split('.')[0]
                print(f'{label:16s} {frame:36s} {RED}missing{RESET} ({short})')
                problems += 1

        print('\nRESULT:', f'{GREEN}complete{RESET}' if problems == 0
              else f'{RED}{problems} problem(s){RESET}')
        return problems


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seconds', type=float, default=10.0)
    ap.add_argument('--config', default=None)
    args = ap.parse_args(argv if argv is not None else sys.argv[1:])

    path = args.config or os.path.join(
        get_package_share_directory('go2_bringup'), 'config', 'interfaces.yaml')
    with open(path) as f:
        cfg = yaml.safe_load(f)

    rclpy.init()
    node = InterfaceCheck(cfg, args.seconds)
    end = time.time() + args.seconds
    try:
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        problems = node.report()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
