"""Make the simulator's leg odometry as bad as a real quadruped's.

Measured here after calibration: CHAMP's leg odometry tracks ground truth to
0.054 m ATE over a 90 s walk — 0.6 % of path. No real quadruped does that. A Go2
on concrete accumulates several percent of distance error and degrees per minute
of heading error, because feet slip, the gait model is approximate and the joint
encoders quantise. With odometry that good, GPS fusion cannot help and the whole
experiment measures nothing.

This node degrades `/odom` into `/odom/degraded` with the three error sources
that dominate on hardware:

* **scale error** — a systematic multiplier on travelled distance (foot slip);
* **heading drift** — a slow random walk plus a constant bias on yaw, which is
  what actually ruins dead reckoning, because a heading error rotates *all*
  subsequent motion;
* **velocity noise** — white noise on the reported twist.

    ros2 run go2_localization odom_degrader --ros-args \\
        -p scale_error:=0.94 -p yaw_bias_deg_s:=0.3 -p yaw_walk_deg_sqrt_s:=0.2

Everything is seeded, so a configuration replays exactly. The degraded stream is
integrated independently of the input pose, so the errors compound the way they
do on a real robot instead of being a per-message perturbation.
"""

import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class OdomDegrader(Node):

    def __init__(self):
        super().__init__('odom_degrader')
        self.declare_parameter('input_topic', '/odom')
        self.declare_parameter('output_topic', '/odom/degraded')
        # 1.0 = no scale error. 0.94 means the robot reports 6 % less than it walked.
        self.declare_parameter('scale_error', 0.94)
        self.declare_parameter('yaw_bias_deg_s', 0.3)
        self.declare_parameter('yaw_walk_deg_sqrt_s', 0.2)
        self.declare_parameter('vel_noise_std', 0.02)        # m/s
        self.declare_parameter('yaw_rate_noise_std', 0.01)   # rad/s
        self.declare_parameter('seed', 0)

        self.scale = float(self.get_parameter('scale_error').value)
        self.yaw_bias = math.radians(float(self.get_parameter('yaw_bias_deg_s').value))
        self.yaw_walk = math.radians(float(self.get_parameter('yaw_walk_deg_sqrt_s').value))
        self.vel_noise = float(self.get_parameter('vel_noise_std').value)
        self.rate_noise = float(self.get_parameter('yaw_rate_noise_std').value)
        self.rng = np.random.default_rng(int(self.get_parameter('seed').value))

        self.x = self.y = self.yaw = 0.0
        self.last_t = None
        self.initialised = False

        self.pub = self.create_publisher(
            Odometry, self.get_parameter('output_topic').value, 20)
        self.create_subscription(
            Odometry, self.get_parameter('input_topic').value, self.on_odom, 20)
        self.get_logger().info(
            f'degrading {self.get_parameter("input_topic").value}: '
            f'scale {self.scale}, yaw bias {math.degrees(self.yaw_bias):.2f} deg/s, '
            f'walk {math.degrees(self.yaw_walk):.2f} deg/sqrt(s)')

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_t is None:
            self.last_t = t
            q = msg.pose.pose.orientation
            self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                  1 - 2 * (q.y ** 2 + q.z ** 2))
            self.x = msg.pose.pose.position.x
            self.y = msg.pose.pose.position.y
            return
        dt = t - self.last_t
        self.last_t = t
        if dt <= 0.0 or dt > 1.0:
            return

        vx = msg.twist.twist.linear.x * self.scale
        vy = msg.twist.twist.linear.y * self.scale
        wz = msg.twist.twist.angular.z
        if self.vel_noise > 0.0:
            vx += self.rng.normal(0.0, self.vel_noise)
            vy += self.rng.normal(0.0, self.vel_noise)
        if self.rate_noise > 0.0:
            wz += self.rng.normal(0.0, self.rate_noise)

        # Heading error is what really destroys dead reckoning: bias integrates
        # linearly, the random walk as sqrt(t), and both rotate every later step.
        self.yaw += (wz + self.yaw_bias) * dt
        self.yaw += self.yaw_walk * math.sqrt(dt) * self.rng.normal()
        self.x += (vx * math.cos(self.yaw) - vy * math.sin(self.yaw)) * dt
        self.y += (vx * math.sin(self.yaw) + vy * math.cos(self.yaw)) * dt

        out = Odometry()
        out.header = msg.header
        out.child_frame_id = msg.child_frame_id
        out.pose.pose.position.x = self.x
        out.pose.pose.position.y = self.y
        out.pose.pose.position.z = msg.pose.pose.position.z
        out.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        out.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        out.twist.twist.linear.x = vx
        out.twist.twist.linear.y = vy
        out.twist.twist.angular.z = wz
        # Covariance the filter can believe: inflated to match the degradation.
        out.pose.covariance[0] = out.pose.covariance[7] = 0.5
        out.pose.covariance[35] = 0.1
        out.twist.covariance[0] = out.twist.covariance[7] = 0.05
        out.twist.covariance[35] = 0.05
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = OdomDegrader()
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
