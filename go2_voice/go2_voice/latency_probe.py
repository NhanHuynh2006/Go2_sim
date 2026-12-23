#!/usr/bin/env python3
"""Measure end-to-end latency: utterance published -> /cmd_vel actually moves.

    ros2 run go2_voice latency_probe -- --trials 30

Uses the simulation clock, so the numbers are deterministic and reproducible in a
way that stopwatch timing on the real robot never is. Reported per stage:

    text -> intent      (parser)
    intent -> voice/cmd (command generation)
    voice/cmd -> cmd_vel (safety layer)

STT time is not included — it is not part of this pipeline. Add it separately
when the recogniser is wired to /voice/text.
"""

import argparse
import json
import statistics as st
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


class LatencyProbe(Node):

    def __init__(self):
        super().__init__('latency_probe')
        self.pub = self.create_publisher(String, '/voice/text', 10)
        self.t_text = None
        self.t_intent = None
        self.t_cmd = None
        self.t_out = None
        self.create_subscription(String, '/voice/intent', self.intent_cb, 10)
        self.create_subscription(Twist, '/voice/cmd', self.cmd_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self.out_cb, 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def intent_cb(self, _msg):
        if self.t_text is not None and self.t_intent is None:
            self.t_intent = self.now()

    def cmd_cb(self, msg):
        moving = abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.angular.z) > 1e-6
        if self.t_text is not None and self.t_cmd is None and moving:
            self.t_cmd = self.now()

    def out_cb(self, msg):
        moving = abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.angular.z) > 1e-6
        if self.t_text is not None and self.t_out is None and moving:
            self.t_out = self.now()

    def trial(self, text, timeout):
        self.t_intent = self.t_cmd = self.t_out = None
        self.t_text = self.now()
        self.pub.publish(String(data=text))
        end = self.t_text + timeout
        while rclpy.ok() and self.now() < end and self.t_out is None:
            rclpy.spin_once(self, timeout_sec=0.02)
        result = {
            'parse_ms': None if self.t_intent is None else (self.t_intent - self.t_text) * 1e3,
            'command_ms': None if self.t_cmd is None else (self.t_cmd - self.t_text) * 1e3,
            'total_ms': None if self.t_out is None else (self.t_out - self.t_text) * 1e3,
        }
        self.pub.publish(String(data='dừng lại'))
        stop_end = self.now() + 1.0
        while rclpy.ok() and self.now() < stop_end:
            rclpy.spin_once(self, timeout_sec=0.02)
        self.t_text = None
        return result


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--trials', type=int, default=20)
    ap.add_argument('--text', default='đi thẳng 1 mét')
    ap.add_argument('--timeout', type=float, default=3.0)
    ap.add_argument('--report', default=None)
    args = ap.parse_args(argv if argv is not None else sys.argv[1:])

    rclpy.init()
    node = LatencyProbe()
    results = []
    try:
        for i in range(args.trials):
            r = node.trial(args.text, args.timeout)
            results.append(r)
            print(f'[{i + 1}/{args.trials}] parse={r["parse_ms"]}, '
                  f'cmd={r["command_ms"]}, total={r["total_ms"]}')
    finally:
        node.destroy_node()
        rclpy.shutdown()

    summary = {}
    for key in ('parse_ms', 'command_ms', 'total_ms'):
        vals = [r[key] for r in results if r[key] is not None]
        summary[key] = {
            'n': len(vals),
            'mean': st.mean(vals) if vals else None,
            'median': st.median(vals) if vals else None,
            'p95': (sorted(vals)[int(0.95 * (len(vals) - 1))] if vals else None),
            'max': max(vals) if vals else None,
        }
    print('\nlatency summary (ms, simulation clock):')
    for key, s in summary.items():
        if s['n']:
            print(f'  {key:11s} n={s["n"]:3d} mean={s["mean"]:7.1f} '
                  f'median={s["median"]:7.1f} p95={s["p95"]:7.1f} max={s["max"]:7.1f}')
        else:
            print(f'  {key:11s} no samples — is the pipeline running?')

    if args.report:
        with open(args.report, 'w') as f:
            json.dump({'trials': results, 'summary': summary}, f, indent=2)
        print(f'report: {args.report}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
