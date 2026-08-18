"""Make the robot actually go the speed it was told to.

Measured on this simulator: commanding 0.4 rad/s yields ~0.25 rad/s of real yaw
rate, and 0.25 m/s yields ~0.13-0.19 m/s, because CHAMP's gait slips. Nav2 plans
in metres and radians and assumes the base tracks its commands; when it does not,
the controller steers too little and drives past the goal - which is exactly the
4.5 m overshoot measured in EXPERIMENTS.md.

This node sits between a planner and the gait controller and scales what it is
asked for, so a request of 0.4 rad/s leaves as whatever produces 0.4 rad/s on the
ground:

    ros2 run go2_navigation cmd_vel_calibrator --ros-args \\
        -p input_topic:=/cmd_vel_nav -p output_topic:=/cmd_vel \\
        -p linear_gain:=1.6 -p angular_gain:=1.6

Two things it deliberately does not do. It does not integrate error (a PID here
would fight Nav2's own control loop), and it never scales a command *up* past
`max_*`, which stays below the gait limits - a calibration factor must not become
a way to exceed the robot's safe envelope.

`--calibrate` measures the gains instead of applying them: it drives a short
straight line and a short turn, compares commanded with ground truth, and prints
the two numbers to put in the parameters.
"""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class CmdVelCalibrator(Node):

    def __init__(self):
        super().__init__('cmd_vel_calibrator')
        self.declare_parameter('input_topic', '/cmd_vel_nav')
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('linear_gain', 2.44)
        self.declare_parameter('angular_gain', 1.70)
        self.declare_parameter('max_linear', 0.30)      # the gait's own limit
        self.declare_parameter('max_angular', 0.50)     # the gait's own limit
        self.declare_parameter('min_linear', 0.06)      # below this the gait stalls

        self.kl = float(self.get_parameter('linear_gain').value)
        self.ka = float(self.get_parameter('angular_gain').value)
        self.max_l = float(self.get_parameter('max_linear').value)
        self.max_a = float(self.get_parameter('max_angular').value)
        self.min_l = float(self.get_parameter('min_linear').value)

        self.pub = self.create_publisher(
            Twist, self.get_parameter('output_topic').value, 10)
        self.create_subscription(
            Twist, self.get_parameter('input_topic').value, self.on_cmd, 10)
        self.get_logger().info(
            f'{self.get_parameter("input_topic").value} -> '
            f'{self.get_parameter("output_topic").value}, '
            f'linear x{self.kl}, angular x{self.ka}')

    def on_cmd(self, msg):
        out = Twist()
        for axis in ('x', 'y'):
            v = getattr(msg.linear, axis) * self.kl
            if 0.0 < abs(v) < self.min_l:
                v = math.copysign(self.min_l, v)
            setattr(out.linear, axis, max(-self.max_l, min(self.max_l, v)))
        w = msg.angular.z * self.ka
        out.angular.z = max(-self.max_a, min(self.max_a, w))
        self.pub.publish(out)


def calibrate():
    """Drive two short profiles and report the gains that would fix them."""
    rclpy.init()
    n = rclpy.create_node('cmd_vel_calibration')
    n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    state = {}

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        state['pose'] = (p.x, p.y,
                         math.atan2(2 * (q.w * q.z + q.x * q.y),
                                    1 - 2 * (q.y ** 2 + q.z ** 2)))

    n.create_subscription(Odometry, '/gazebo/odom', on_odom, 10)
    for _ in range(80):
        rclpy.spin_once(n, timeout_sec=0.05)
    if 'pose' not in state:
        print('no ground truth on /gazebo/odom')
        rclpy.shutdown()
        return

    def drive(vx, wz, secs):
        start = state['pose']
        tw = Twist()
        tw.linear.x, tw.angular.z = vx, wz
        t0 = time.time()
        while time.time() - t0 < secs:
            pub.publish(tw)
            rclpy.spin_once(n, timeout_sec=0.05)
        pub.publish(Twist())
        for _ in range(40):
            rclpy.spin_once(n, timeout_sec=0.05)
        end = state['pose']
        dist = math.dist(end[:2], start[:2])
        dyaw = (end[2] - start[2] + math.pi) % (2 * math.pi) - math.pi
        return dist, dyaw

    print('measuring linear ...')
    dist, _ = drive(0.25, 0.0, 20.0)
    achieved_v = dist / 20.0
    print(f'  commanded 0.250 m/s, achieved {achieved_v:.3f} m/s '
          f'-> linear_gain {0.25 / max(achieved_v, 1e-6):.2f}')

    print('measuring angular ...')
    _, dyaw = drive(0.0, 0.4, 15.0)
    achieved_w = abs(dyaw) / 15.0
    print(f'  commanded 0.400 rad/s, achieved {achieved_w:.3f} rad/s '
          f'-> angular_gain {0.4 / max(achieved_w, 1e-6):.2f}')
    rclpy.shutdown()


def main(args=None):
    if '--calibrate' in (args or sys.argv):
        calibrate()
        return
    rclpy.init(args=args)
    node = CmdVelCalibrator()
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
