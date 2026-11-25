#!/usr/bin/env python3
"""The three IMUs, de-biased and turned into base_link, so the EKF can use them.

    ros2 run go2_perception imu_bias        # on the Orin

    /go2/imu/data     (Go2 body)    ─┐                     ┌─▶ /go2/imu/body/level
    /go2/camera/imu   (D435i)       ─┼─ bias, rotation ────┼─▶ /go2/imu/camera/level
    /go2/ouster/imu   (OS1)         ─┘                     └─▶ /go2/imu/ouster/level

Why this node exists. Fusing the raw gyros into the EKF made heading *worse*,
not better: standing still on 2026-09-15 the fused yaw drifted 1.7 deg in 20 s
(5 deg a minute, ~50 deg over an eight-minute run) while /go2/odom moved
0.2 deg. The gyros are not noisy, they are *offset* -- measured with the robot
still: OS1 -0.244, Go2 body +0.114, D435i -0.025 deg/s about z. An offset is
exactly what an integrator turns into drift.

So every gyro is corrected before it is fused:

* **Bias**: while the robot is standing still -- its own odometry reports no
  speed and no turn -- the average of each gyro is its bias. Seeded from the
  first second of stillness, then followed slowly (a gyro's bias moves with
  temperature), and never updated while the robot moves. It is saved to
  ``~/go2_maps/imu_bias.txt`` and reloaded at start, so a restart mid-run does
  not begin with a raw gyro again.
* **Rotation into base_link**: each IMU is bolted on at a different angle, and
  robot_localization would otherwise have to be given a TF for each. The
  D435i's IMU reports in the optical convention (x right, y down, z forward)
  and the OS1's in its own sensor frame; both are rotated through the mount
  that lidar_calibrate and camera_calibrate measured. A mount that is 10 deg
  out mixes that much roll rate into yaw rate.

Orientation is not republished (covariance -1, "unknown"): the Go2's own
orientation is already in /go2/imu/data and the other two have no magnetometer
to make an absolute heading with. What this node provides is clean *rates*.
"""

import json
import math
import os
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from go2_perception import camera_geometry as cg


class Bias:
    """The average of a gyro while the robot is still.

    Seeded with the mean of the first `seed` still samples, then followed with
    an exponential average slow enough (`alpha`) that a few hundred samples of
    a robot that only looks still cannot move it far. Samples taken while the
    robot moves are not bias, they are signal, and are ignored.
    """

    def __init__(self, seed=200, alpha=0.002, limit=0.2):
        self.seed = seed
        self.alpha = alpha
        self.limit = limit                      # rad/s a plausible bias stays under
        self.value = np.zeros(3)
        self.samples = []
        self.ready = False
        self.count = 0

    def update(self, gyro, still):
        if not still:
            return self.value
        self.count += 1
        if not self.ready:
            self.samples.append(np.asarray(gyro, float))
            if len(self.samples) >= self.seed:
                self.value = np.median(np.array(self.samples), axis=0)
                self.samples = []
                self.ready = True
            return self.value
        self.value = (1.0 - self.alpha) * self.value + self.alpha * np.asarray(gyro, float)
        self.value = np.clip(self.value, -self.limit, self.limit)
        return self.value

    def load(self, value):
        self.value = np.asarray(value, float)
        self.ready = True


class ImuBias(Node):

    def __init__(self):
        super().__init__('imu_bias')
        p = self.declare_parameter
        p('odom_topic', '/go2/odom')
        p('still_speed', 0.03)              # m/s the odometry may still report
        p('still_turn', 0.03)               # rad/s
        p('still_after', 0.5)               # s of quiet before samples count
        p('camera_extrinsic', os.path.expanduser('~/go2_maps/camera_extrinsic.txt'))
        p('ouster_extrinsic', os.path.expanduser('~/go2_maps/ouster_extrinsic.txt'))
        p('store', os.path.expanduser('~/go2_maps/imu_bias.txt'))
        g = lambda k: self.get_parameter(k).value                 # noqa: E731
        self.still_speed = float(g('still_speed'))
        self.still_turn = float(g('still_turn'))
        self.still_after = float(g('still_after'))
        self.store = str(g('store'))

        cam = cg.load_extrinsic(str(g('camera_extrinsic')))
        os1 = cg.load_extrinsic(str(g('ouster_extrinsic')))
        # base_link <- sensor for the gyro axes. The D435i's IMU frame is the
        # optical one; the OS1's is its sensor frame; the Go2's is the body.
        rotations = {
            'body': np.eye(3),
            'camera': cg.extrinsic_matrices(cam)[0] @ cg.R_LINK_OPTICAL,
            'ouster': cg.extrinsic_matrices(os1)[0],
        }
        self.calibrated = {'camera': bool(cam['calibrated']), 'ouster': bool(os1['calibrated'])}

        be = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.rot = rotations
        self.bias = {k: Bias() for k in rotations}
        self.rate = {k: 0 for k in rotations}
        self.pubs = {}
        for name, topic in (('body', '/go2/imu/data'), ('camera', '/go2/camera/imu'),
                            ('ouster', '/go2/ouster/imu')):
            self.pubs[name] = self.create_publisher(Imu, '/go2/imu/%s/level' % name, be)
            self.create_subscription(Imu, topic,
                                     lambda m, n=name: self.on_imu(m, n), be)
        self.create_subscription(Odometry, str(g('odom_topic')), self.on_odom, be)
        self.pub_status = self.create_publisher(String, '/go2/imu/bias', 1)
        self.moving_since = time.monotonic()
        self.load()
        self.create_timer(1.0, self.report)
        self.create_timer(30.0, self.save)
        self.get_logger().info('de-biasing 3 IMUs into base_link; camera mount %s, '
                               'Ouster mount %s'
                               % ('calibrated' if self.calibrated['camera'] else 'DEFAULT GUESS',
                                  'calibrated' if self.calibrated['ouster'] else 'DEFAULT GUESS'))

    # -- stillness ----------------------------------------------------------
    def on_odom(self, msg):
        t = msg.twist.twist
        if (math.hypot(t.linear.x, t.linear.y) > self.still_speed
                or abs(t.angular.z) > self.still_turn):
            self.moving_since = time.monotonic()

    def still(self):
        return time.monotonic() - self.moving_since > self.still_after

    # -- the IMUs -----------------------------------------------------------
    def on_imu(self, msg, name):
        r = self.rot[name]
        gyro = r @ np.array([msg.angular_velocity.x, msg.angular_velocity.y,
                             msg.angular_velocity.z])
        accel = r @ np.array([msg.linear_acceleration.x, msg.linear_acceleration.y,
                              msg.linear_acceleration.z])
        bias = self.bias[name].update(gyro, self.still())
        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link'
        out.orientation_covariance[0] = -1.0          # rates only; see the module docstring
        clean = gyro - bias
        out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z = clean
        out.linear_acceleration.x, out.linear_acceleration.y, out.linear_acceleration.z = accel
        out.angular_velocity_covariance = msg.angular_velocity_covariance
        out.linear_acceleration_covariance = msg.linear_acceleration_covariance
        if out.angular_velocity_covariance[0] <= 0.0:
            for i in (0, 4, 8):
                out.angular_velocity_covariance[i] = 0.01 ** 2
        self.pubs[name].publish(out)
        self.rate[name] += 1

    # -- keeping it across restarts -----------------------------------------
    def load(self):
        try:
            with open(self.store) as fh:
                data = json.load(fh)
        except (OSError, ValueError):
            return
        for name, value in data.get('bias', {}).items():
            if name in self.bias and len(value) == 3:
                self.bias[name].load(value)
        self.get_logger().info('loaded gyro bias from %s: %s' % (self.store, self.summary()))

    def save(self):
        if not any(b.ready for b in self.bias.values()):
            return
        try:
            os.makedirs(os.path.dirname(self.store), exist_ok=True)
            with open(self.store, 'w') as fh:
                json.dump({'bias': {k: list(b.value) for k, b in self.bias.items()},
                           'written': time.strftime('%Y-%m-%d %H:%M:%S')}, fh, indent=1)
        except OSError as exc:                                    # noqa: BLE001
            self.get_logger().warning('cannot save %s: %r' % (self.store, exc), once=True)

    def summary(self):
        return {k: [round(math.degrees(v), 3) for v in b.value] for k, b in self.bias.items()}

    def report(self):
        self.pub_status.publish(String(data=json.dumps({
            'still': self.still(),
            'bias_deg_s': self.summary(),
            'ready': {k: b.ready for k, b in self.bias.items()},
            'still_samples': {k: b.count for k, b in self.bias.items()},
            'hz': dict(self.rate),
            'mounts': self.calibrated,
        })))
        self.rate = {k: 0 for k in self.rate}


def main(args=None):
    rclpy.init(args=args)
    node = ImuBias()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
