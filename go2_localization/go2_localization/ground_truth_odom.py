#!/usr/bin/env python3
"""Publish the simulator's exact robot pose as /ground_truth/odom.

Two sources are supported:

* ``odom`` (default) — /gazebo/odom, produced by gz-sim-odometry-publisher-system
  in unitree_go2_gazebo.xacro. It is a noise-free pose relative to the spawn
  point, and unitree_go2_launch.py bridges it under that name precisely so it can
  never be mistaken for (or collide with) the estimated /odom.
* ``pose_v`` — /ground_truth/pose_v, the gz-sim-pose-publisher-system output.
  Useful when a specific link's pose is wanted rather than the model origin.

The world origin, the <spherical_coordinates> datum and the spawn point all
coincide, and navsat_transform anchors the map frame at the first fix, so ground
truth in the world frame is directly comparable to the EKF pose in the map frame
with no trajectory alignment. That is what makes an absolute ATE meaningful here.
"""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from tf2_msgs.msg import TFMessage


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GroundTruthOdom(Node):

    def __init__(self):
        super().__init__('ground_truth_odom')

        self.declare_parameter('source', 'odom')            # 'odom' | 'pose_v'
        self.declare_parameter('input_topic', '/gazebo/odom')
        self.declare_parameter('pose_v_topic', '/ground_truth/pose_v')
        self.declare_parameter('output_topic', '/ground_truth/odom')
        # pose_v mode: the pose publisher names link entries "go2/base_link".
        self.declare_parameter('target_child_frames', ['go2', 'go2/base_link', 'base_link'])
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_link')
        # Offset of the spawn point in the map frame, if the robot is not spawned
        # at the world origin (world_init_x / world_init_y of the sim launch).
        self.declare_parameter('offset_x', 0.0)
        self.declare_parameter('offset_y', 0.0)

        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value
        self.offset = (float(self.get_parameter('offset_x').value),
                       float(self.get_parameter('offset_y').value))
        self.targets = list(self.get_parameter('target_child_frames').value)

        self.count = 0
        self.matched = None
        self.seen_frames = set()

        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=10,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(
            Odometry, self.get_parameter('output_topic').value, qos)

        self.source = self.get_parameter('source').value
        if self.source == 'pose_v':
            self.input_topic = self.get_parameter('pose_v_topic').value
            self.sub = self.create_subscription(
                TFMessage, self.input_topic, self.pose_v_cb, qos)
        else:
            self.input_topic = self.get_parameter('input_topic').value
            self.sub = self.create_subscription(
                Odometry, self.input_topic, self.odom_cb, qos)

        self.create_timer(5.0, self._warn_if_silent)
        self.get_logger().info(
            f'ground truth: {self.source} from {self.input_topic} -> '
            f'{self.get_parameter("output_topic").value}')

    def _warn_if_silent(self):
        if self.count:
            return
        extra = (f' seen frames: {sorted(self.seen_frames)}'
                 if self.seen_frames else '')
        self.get_logger().warning(
            f'nothing published yet from {self.input_topic} — is the simulation '
            f'running with ground_truth:=true?{extra}')

    def odom_cb(self, msg: Odometry):
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame_id
        out.child_frame_id = self.child_frame_id
        out.pose.pose = msg.pose.pose
        out.pose.pose.position.x += self.offset[0]
        out.pose.pose.position.y += self.offset[1]
        out.twist = msg.twist
        self.pub.publish(out)
        self.count += 1

    def pose_v_cb(self, msg: TFMessage):
        tf = self._pick(msg)
        if tf is None:
            return
        out = Odometry()
        out.header.stamp = tf.header.stamp
        out.header.frame_id = self.frame_id
        out.child_frame_id = self.child_frame_id
        out.pose.pose.position.x = tf.transform.translation.x + self.offset[0]
        out.pose.pose.position.y = tf.transform.translation.y + self.offset[1]
        out.pose.pose.position.z = tf.transform.translation.z
        out.pose.pose.orientation = tf.transform.rotation
        self.pub.publish(out)
        self.count += 1

    def _pick(self, msg):
        for tf in msg.transforms:
            self.seen_frames.add(tf.child_frame_id)
        if self.matched is not None:
            return next((tf for tf in msg.transforms
                         if tf.child_frame_id == self.matched), None)
        for want in self.targets:
            for tf in msg.transforms:
                if tf.child_frame_id == want:
                    self.matched = want
                    self.get_logger().info(f'locked ground truth onto "{want}"')
                    return tf
        return None


def main():
    rclpy.init()
    node = GroundTruthOdom()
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
