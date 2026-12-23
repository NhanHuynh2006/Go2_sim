#!/usr/bin/env python3
"""Drive the robot along a fixed, open-loop /cmd_vel schedule.

Open loop on purpose: every configuration in the experiment matrix then receives
the *same* commanded motion, so differences in the logged trajectories come from
the estimators, not from a controller reacting to its own (different) estimate.

Speeds are capped below the gait limits in unitree_go2_sim/config/gait/gait.yaml
(max_linear_velocity_x 0.3, max_angular_velocity_z 0.5).
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool


class WaypointDriver(Node):

    PATTERNS = ('rectangle', 'figure8', 'straight', 'square_loop')

    def __init__(self):
        super().__init__('waypoint_driver')

        self.declare_parameter('pattern', 'rectangle')
        self.declare_parameter('linear_speed', 0.25)     # m/s
        self.declare_parameter('angular_speed', 0.4)     # rad/s
        self.declare_parameter('side_length', 8.0)       # m
        self.declare_parameter('short_side', 5.0)        # m (rectangle)
        self.declare_parameter('laps', 1)
        self.declare_parameter('settle_time', 5.0)       # s standing still first
        self.declare_parameter('publish_rate', 20.0)     # Hz
        self.declare_parameter('cmd_topic', '/cmd_vel')
        # Exit once the schedule is done, so a finished run cannot publish over
        # the next one.
        self.declare_parameter('shutdown_when_done', True)

        self.v = float(self.get_parameter('linear_speed').value)
        self.w = float(self.get_parameter('angular_speed').value)
        self.rate = float(self.get_parameter('publish_rate').value)

        self.pub = self.create_publisher(Twist, self.get_parameter('cmd_topic').value, 10)
        self.done_pub = self.create_publisher(Bool, '/experiment/done', 1)

        self.plan = self._build_plan()
        self.total = sum(seg[0] for seg in self.plan)
        self.t0 = None
        self.finished = False
        self.stop_at = 0.0
        self.shutdown_when_done = bool(
            self.get_parameter('shutdown_when_done').value)
        self.timer = self.create_timer(1.0 / self.rate, self.tick)

        self.get_logger().info(
            f'pattern={self.get_parameter("pattern").value} '
            f'v={self.v} m/s w={self.w} rad/s, schedule {self.total:.1f} s')

    def _build_plan(self):
        """List of (duration_s, vx, wz)."""
        pattern = self.get_parameter('pattern').value
        if pattern not in self.PATTERNS:
            self.get_logger().warning(f'unknown pattern "{pattern}", using rectangle')
            pattern = 'rectangle'
        long_side = float(self.get_parameter('side_length').value)
        short_side = float(self.get_parameter('short_side').value)
        laps = int(self.get_parameter('laps').value)
        settle = float(self.get_parameter('settle_time').value)
        turn_90 = (math.pi / 2.0) / self.w

        plan = [(settle, 0.0, 0.0)]
        if pattern == 'straight':
            plan.append((long_side / self.v, self.v, 0.0))
        elif pattern == 'figure8':
            # Two full circles of radius v/w in opposite directions.
            circle = (2.0 * math.pi) / self.w
            for _ in range(laps):
                plan.append((circle, self.v, self.w))
                plan.append((circle, self.v, -self.w))
        else:
            sides = ((long_side, short_side) if pattern == 'rectangle'
                     else (long_side, long_side))
            for _ in range(laps):
                for side in (sides[0], sides[1], sides[0], sides[1]):
                    plan.append((side / self.v, self.v, 0.0))
                    plan.append((1.0, 0.0, 0.0))          # settle before turning
                    plan.append((turn_90, 0.0, self.w))
                    plan.append((1.0, 0.0, 0.0))
        plan.append((3.0, 0.0, 0.0))
        return plan

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        elapsed = now - self.t0

        cmd = Twist()
        acc = 0.0
        for dur, vx, wz in self.plan:
            if elapsed < acc + dur:
                cmd.linear.x = vx
                cmd.angular.z = wz
                break
            acc += dur
        else:
            if not self.finished:
                self.finished = True
                self.get_logger().info(f'schedule complete after {elapsed:.1f} s')
                self.done_pub.publish(Bool(data=True))
                self.pub.publish(Twist())
                self.stop_at = now
            # Keep publishing the stop for a moment so it is not missed, then go
            # quiet. A finished driver that keeps publishing zeros outlives its
            # run and fights the next one: three of these were alive at once here
            # and pinned the robot in place for a whole experiment.
            elif now - self.stop_at < 1.0:
                self.pub.publish(Twist())
            elif self.shutdown_when_done:
                raise SystemExit
            return

        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = WaypointDriver()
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
