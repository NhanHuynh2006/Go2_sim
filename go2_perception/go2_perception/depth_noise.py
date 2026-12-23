#!/usr/bin/env python3
"""Make the simulated depth image behave like a real D455.

Gazebo returns geometrically perfect depth. A real stereo depth camera has

* axial noise growing with the square of the distance,
  sigma_z ~= k * z^2  (k ~ 1e-3 for the D455 baseline/focal ratio),
* invalid pixels — no texture, occlusion, sunlight — that come back as 0/NaN,
* a hard maximum range beyond which nothing is returned.

A perception stack tuned against noise-free depth looks great in the sim and
falls apart on the robot; this node removes that illusion. It republishes to
/d455/depth_image_noisy so the clean image stays available for comparison.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image


class DepthNoise(Node):

    def __init__(self):
        super().__init__('depth_noise')
        self.declare_parameter('input_topic', '/d455/depth_image')
        self.declare_parameter('output_topic', '/d455/depth_image_noisy')
        self.declare_parameter('axial_noise_k', 1.0e-3)   # sigma = k * z^2 [m]
        self.declare_parameter('lateral_jitter_px', 0.0)  # 0 disables
        self.declare_parameter('invalid_ratio', 0.02)     # fraction of dropped pixels
        self.declare_parameter('max_range', 20.0)
        self.declare_parameter('min_range', 0.2)
        self.declare_parameter('seed', 0)

        self.k = float(self.get_parameter('axial_noise_k').value)
        self.invalid_ratio = float(self.get_parameter('invalid_ratio').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.min_range = float(self.get_parameter('min_range').value)
        self.jitter = float(self.get_parameter('lateral_jitter_px').value)
        self.rng = np.random.default_rng(int(self.get_parameter('seed').value))

        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=5,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(
            Image, self.get_parameter('output_topic').value, qos)
        self.sub = self.create_subscription(
            Image, self.get_parameter('input_topic').value, self.cb, qos)
        self.get_logger().info(
            f'depth noise: sigma = {self.k}*z^2 m, {100 * self.invalid_ratio:.1f}% dropouts, '
            f'range [{self.min_range}, {self.max_range}] m')

    def cb(self, msg: Image):
        if msg.encoding == '32FC1':
            z = np.frombuffer(msg.data, dtype=np.float32).reshape(
                msg.height, msg.width).astype(np.float32).copy()
            scale = 1.0
        elif msg.encoding == '16UC1':
            z = np.frombuffer(msg.data, dtype=np.uint16).reshape(
                msg.height, msg.width).astype(np.float32) / 1000.0
            scale = 1000.0
        else:
            self.get_logger().warning(f'unsupported encoding {msg.encoding}', once=True)
            return

        valid = np.isfinite(z) & (z > 0.0)
        sigma = self.k * np.square(z, where=valid, out=np.zeros_like(z))
        z = np.where(valid, z + self.rng.normal(0.0, 1.0, z.shape) * sigma, z)

        if self.jitter > 0.0:
            shift = self.rng.integers(-int(self.jitter), int(self.jitter) + 1, 2)
            z = np.roll(z, shift, axis=(0, 1))

        z[~np.isfinite(z)] = 0.0
        z[(z < self.min_range) | (z > self.max_range)] = 0.0
        if self.invalid_ratio > 0.0:
            drop = self.rng.random(z.shape) < self.invalid_ratio
            z[drop] = 0.0

        out = Image()
        out.header = msg.header
        out.height, out.width = msg.height, msg.width
        out.encoding = msg.encoding
        out.is_bigendian = msg.is_bigendian
        out.step = msg.step
        if scale == 1.0:
            out.data = z.astype(np.float32).tobytes()
        else:
            out.data = (z * scale).astype(np.uint16).tobytes()
        self.pub.publish(out)


def main():
    rclpy.init()
    node = DepthNoise()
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
