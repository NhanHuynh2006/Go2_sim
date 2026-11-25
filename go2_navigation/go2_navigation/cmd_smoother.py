#!/usr/bin/env python3
"""A steady, acceleration-limited command stream between the planner and the Go2.

    ros2 run go2_navigation cmd_smoother      # /go2/cmd_vel_raw -> /go2/cmd_vel at 50 Hz

The same job as Nav2's velocity smoother (nav2_velocity_smoother), for the same
reasons, measured on this robot on 2026-09-16:

* **The stream must never stop.** The planner computed and published in one
  Python process; when a cycle ran long the bridge saw nothing for 0.5 s, sent
  StopMove, and restarted the gait when commands came back -- six times in one
  run, felt as the robot "nhấp nhấp" in place. Here a separate process publishes
  at a fixed rate whatever the planner does, holding the last command briefly
  and then braking to zero, never to a sudden stop.
* **Commands must not jump.** The planner's output flipped between 0 and
  0.3 m/s from one 0.1 s cycle to the next, and each flip became a stumble.
  Every axis is acceleration- and deceleration-limited, and the limit scales
  all axes together so a turn stays the turn that was asked for, only slower
  to build.
* **Tiny commands are noise.** A 0.01 m/s request makes a quadruped shuffle; it
  is zeroed.

After ``silence_after`` seconds with no input at all it stops publishing, so a
controller that was shut down on purpose still lets the bridge stop the robot.
"""

import json

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


class Smoother:
    """The smoothing itself, free of ROS so it can be tested."""

    def __init__(self, max_vel=(1.0, 0.3, 0.8), max_accel=(0.6, 0.5, 1.5),
                 max_decel=(1.0, 0.8, 2.5), deadband=(0.02, 0.02, 0.03),
                 hold=0.25, timeout=0.5):
        self.max_vel, self.max_accel, self.max_decel = max_vel, max_accel, max_decel
        self.deadband = deadband
        self.hold, self.timeout = hold, timeout
        self.current = [0.0, 0.0, 0.0]
        self.target = [0.0, 0.0, 0.0]
        self.last_input = None

    def command(self, v, now):
        self.target = [max(-m, min(m, float(x))) for x, m in zip(v, self.max_vel)]
        self.target = [0.0 if abs(x) < d else x for x, d in zip(self.target, self.deadband)]
        self.last_input = now

    def step(self, dt, now):
        target = self.target
        if self.last_input is None or now - self.last_input > self.timeout:
            target = [0.0, 0.0, 0.0]              # input gone: brake, do not freeze
        # largest change each axis may make this step
        ratios = []
        deltas = []
        for i in range(3):
            want = target[i] - self.current[i]
            speeding_up = abs(target[i]) > abs(self.current[i]) and target[i] * self.current[i] >= 0
            lim = (self.max_accel[i] if speeding_up else self.max_decel[i]) * dt
            deltas.append(want)
            ratios.append(1.0 if abs(want) <= lim else lim / abs(want))
        # one ratio for all axes keeps the direction of the change, so the arc
        # being driven keeps its curvature while it builds up
        r = min(ratios)
        self.current = [c + r * d for c, d in zip(self.current, deltas)]
        self.current = [0.0 if abs(c) < 1e-4 else c for c in self.current]
        return list(self.current)


class CmdSmoother(Node):

    def __init__(self):
        super().__init__('cmd_smoother')
        p = self.declare_parameter
        p('input_topic', '/go2/cmd_vel_raw')
        p('output_topic', '/go2/cmd_vel')
        p('rate', 50.0)
        p('max_velocity', [1.0, 0.3, 0.8])
        p('max_accel', [0.6, 0.5, 1.5])
        p('max_decel', [1.0, 0.8, 2.5])
        p('deadband', [0.02, 0.02, 0.03])
        p('timeout', 0.5)
        p('silence_after', 3.0)
        g = lambda k: self.get_parameter(k).value                  # noqa: E731
        self.sm = Smoother(tuple(g('max_velocity')), tuple(g('max_accel')), tuple(g('max_decel')),
                           tuple(g('deadband')), timeout=float(g('timeout')))
        self.silence_after = float(g('silence_after'))
        self.dt = 1.0 / float(g('rate'))
        self.pub = self.create_publisher(Twist, str(g('output_topic')), 10)
        self.pub_status = self.create_publisher(String, '/go2/cmd_smoother/status', 1)
        self.create_subscription(Twist, str(g('input_topic')), self.on_cmd, 10)
        self.inputs = 0
        self.create_timer(self.dt, self.tick)
        self.create_timer(1.0, self.report)
        self.get_logger().info('%s -> %s at %.0f Hz, accel %s, decel %s'
                               % (g('input_topic'), g('output_topic'), 1.0 / self.dt,
                                  list(g('max_accel')), list(g('max_decel'))))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg):
        self.sm.command((msg.linear.x, msg.linear.y, msg.angular.z), self.now())
        self.inputs += 1

    def tick(self):
        now = self.now()
        if self.sm.last_input is None:
            return
        v = self.sm.step(self.dt, now)
        if now - self.sm.last_input > self.silence_after and not any(v):
            return                                 # nobody is driving: let the bridge stop
        out = Twist()
        out.linear.x, out.linear.y, out.angular.z = v
        self.pub.publish(out)

    def report(self):
        self.pub_status.publish(String(data=json.dumps({
            'inputs_per_s': self.inputs, 'current': [round(x, 3) for x in self.sm.current],
            'target': [round(x, 3) for x in self.sm.target]})))
        self.inputs = 0


def main(args=None):
    rclpy.init(args=args)
    node = CmdSmoother()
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
