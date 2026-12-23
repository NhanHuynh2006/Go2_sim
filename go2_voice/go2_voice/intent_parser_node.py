#!/usr/bin/env python3
"""ROS wrapper around the Vietnamese intent parser.

    /voice/text (std_msgs/String)  ->  /voice/intent (std_msgs/String, JSON)
                                   ->  /voice/cmd    (geometry_msgs/Twist)

/voice/cmd goes to safety_layer, never straight to /cmd_vel: this node decides
*what was said*, the safety layer decides *what the robot is allowed to do*.

Speech-to-text is out of scope here — feed /voice/text from whichever STT is in
use (Whisper, PhoWhisper, Google STT, or a keyboard for testing):

    ros2 topic pub --once /voice/text std_msgs/String "{data: 'đi thẳng 2 mét'}"
"""

import json

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

from go2_voice.intent_parser import Action, parse

# Duration-limited motions: the intent says "2 metres", the node keeps publishing
# for the time that takes at the configured speed, then stops on its own.
_TIMED = {Action.FORWARD, Action.BACKWARD, Action.STRAFE_LEFT, Action.STRAFE_RIGHT,
          Action.TURN_LEFT, Action.TURN_RIGHT, Action.TURN_AROUND}


class IntentParserNode(Node):

    def __init__(self):
        super().__init__('intent_parser')
        self.declare_parameter('text_topic', '/voice/text')
        self.declare_parameter('intent_topic', '/voice/intent')
        self.declare_parameter('cmd_topic', '/voice/cmd')
        self.declare_parameter('linear_speed', 0.2)       # m/s, below the gait limit
        self.declare_parameter('lateral_speed', 0.15)
        self.declare_parameter('angular_speed', 0.35)     # rad/s
        self.declare_parameter('default_distance', 1.0)   # m when none is said
        self.declare_parameter('default_angle_deg', 90.0)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('max_command_time', 30.0)  # s hard ceiling per utterance

        self.v = float(self.get_parameter('linear_speed').value)
        self.vy = float(self.get_parameter('lateral_speed').value)
        self.w = float(self.get_parameter('angular_speed').value)
        self.max_time = float(self.get_parameter('max_command_time').value)

        self.active = None      # (Twist, end_time)
        self.cmd_pub = self.create_publisher(
            Twist, self.get_parameter('cmd_topic').value, 10)
        self.intent_pub = self.create_publisher(
            String, self.get_parameter('intent_topic').value, 10)
        self.create_subscription(
            String, self.get_parameter('text_topic').value, self.on_text, 10)
        self.create_timer(1.0 / float(self.get_parameter('publish_rate').value), self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_text(self, msg: String):
        intent = parse(msg.data,
                       default_distance=float(self.get_parameter('default_distance').value),
                       default_angle_deg=float(self.get_parameter('default_angle_deg').value))
        self.intent_pub.publish(String(data=json.dumps({
            'action': intent.action.value,
            'distance_m': intent.distance_m,
            'angle_rad': intent.angle_rad,
            'speed_scale': intent.speed_scale,
            'reason': intent.reason,
            'matched': intent.matched,
            'text': intent.text,
        }, ensure_ascii=False)))

        if intent.action in (Action.UNKNOWN, Action.AMBIGUOUS):
            self.get_logger().warning(
                f'"{msg.data}" -> {intent.action.value} ({intent.reason}); ignoring')
            self.active = None
            self.cmd_pub.publish(Twist())
            return

        if intent.action is Action.STOP:
            self.get_logger().info(f'"{msg.data}" -> stop')
            self.active = None
            self.cmd_pub.publish(Twist())
            return

        if intent.action in (Action.SPEED_UP, Action.SLOW_DOWN):
            # Modifier without a movement: scale whatever is currently running.
            if self.active is None:
                self.get_logger().info('speed modifier with nothing running; ignoring')
                return
            twist, end = self.active
            twist.linear.x *= intent.speed_scale
            twist.linear.y *= intent.speed_scale
            twist.angular.z *= intent.speed_scale
            self.active = (twist, end)
            return

        twist = Twist()
        scale = intent.speed_scale
        if intent.action is Action.FORWARD:
            twist.linear.x = self.v * scale
            duration = intent.distance_m / max(twist.linear.x, 1e-3)
        elif intent.action is Action.BACKWARD:
            twist.linear.x = -self.v * scale
            duration = intent.distance_m / max(abs(twist.linear.x), 1e-3)
        elif intent.action is Action.STRAFE_LEFT:
            twist.linear.y = self.vy * scale
            duration = intent.distance_m / max(twist.linear.y, 1e-3)
        elif intent.action is Action.STRAFE_RIGHT:
            twist.linear.y = -self.vy * scale
            duration = intent.distance_m / max(abs(twist.linear.y), 1e-3)
        elif intent.action is Action.TURN_LEFT:
            twist.angular.z = self.w * scale
            duration = intent.angle_rad / max(twist.angular.z, 1e-3)
        elif intent.action is Action.TURN_RIGHT:
            twist.angular.z = -self.w * scale
            duration = intent.angle_rad / max(abs(twist.angular.z), 1e-3)
        else:                                    # TURN_AROUND
            twist.angular.z = self.w * scale
            duration = intent.angle_rad / max(twist.angular.z, 1e-3)

        duration = min(duration, self.max_time)
        self.active = (twist, self.now() + duration)
        self.get_logger().info(
            f'"{msg.data}" -> {intent.action.value} for {duration:.1f} s '
            f'(vx={twist.linear.x:.2f} vy={twist.linear.y:.2f} wz={twist.angular.z:.2f})')

    def tick(self):
        if self.active is None:
            self.cmd_pub.publish(Twist())
            return
        twist, end = self.active
        if self.now() >= end:
            self.active = None
            self.cmd_pub.publish(Twist())
            return
        self.cmd_pub.publish(twist)


def main():
    rclpy.init()
    node = IntentParserNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
