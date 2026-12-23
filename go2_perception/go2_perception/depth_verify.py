#!/usr/bin/env python3
"""Phase 3 check: is the simulated D455 actually usable?

    ros2 run go2_perception depth_verify

Runs for a few seconds and prints a PASS/FAIL report on the three things that
silently break a depth pipeline:

1. intrinsics — fx, fy, cx, cy present and consistent with the image size;
2. frames — camera_info / image frame_id vs the URDF's optical frame, and whether
   the REP-103 optical frame (Z forward, X right) exists in TF at all;
3. depth content — encoding, valid-pixel ratio, min/max range, and how the
   observed maximum compares to the <clip><far> of the sensor.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_ros import Buffer, TransformListener

OK = '\033[92mPASS\033[0m'
BAD = '\033[91mFAIL\033[0m'
MEH = '\033[93mWARN\033[0m'


class DepthVerify(Node):

    def __init__(self):
        super().__init__('depth_verify')
        self.declare_parameter('camera_info_topic', '/d455/camera_info')
        self.declare_parameter('depth_topic', '/d455/depth_image')
        self.declare_parameter('points_topic', '/d455/points')
        self.declare_parameter('optical_frame', 'd455_camera_depth_optical_frame')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('expected_far_clip', 20.0)
        self.declare_parameter('check_seconds', 8.0)

        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=5,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.info = None
        self.depth = None
        self.depth_stats = None
        self.cloud = None
        self.counts = {'info': 0, 'depth': 0, 'cloud': 0}

        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.info_cb, qos)
        self.create_subscription(Image, self.get_parameter('depth_topic').value,
                                 self.depth_cb, qos)
        self.create_subscription(PointCloud2, self.get_parameter('points_topic').value,
                                 self.cloud_cb, qos)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.t_end = self.get_clock().now().nanoseconds * 1e-9 + \
            float(self.get_parameter('check_seconds').value)
        self.create_timer(0.5, self.tick)

    def info_cb(self, msg):
        self.info = msg
        self.counts['info'] += 1

    def cloud_cb(self, msg):
        self.cloud = msg
        self.counts['cloud'] += 1

    def depth_cb(self, msg):
        self.depth = msg
        self.counts['depth'] += 1
        if msg.encoding == '32FC1':
            arr = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
        elif msg.encoding == '16UC1':
            arr = np.frombuffer(msg.data, dtype=np.uint16).reshape(
                msg.height, msg.width).astype(np.float32) / 1000.0
        else:
            self.depth_stats = None
            return
        finite = arr[np.isfinite(arr) & (arr > 0.0)]
        self.depth_stats = {
            'valid_ratio': float(len(finite)) / arr.size if arr.size else 0.0,
            'min': float(finite.min()) if len(finite) else float('nan'),
            'max': float(finite.max()) if len(finite) else float('nan'),
            'median': float(np.median(finite)) if len(finite) else float('nan'),
        }

    def tick(self):
        if self.get_clock().now().nanoseconds * 1e-9 < self.t_end:
            return
        self.report()
        raise SystemExit

    def report(self):
        p = self.get_parameter
        fails = 0
        print('\n===== D455 depth verification =====')
        for k, topic in (('info', p('camera_info_topic').value),
                         ('depth', p('depth_topic').value),
                         ('cloud', p('points_topic').value)):
            state = OK if self.counts[k] else BAD
            fails += 0 if self.counts[k] else 1
            print(f'[{state}] {topic}: {self.counts[k]} messages')

        if self.info:
            k = self.info.k
            fx, fy, cx, cy = k[0], k[4], k[2], k[5]
            good = all(math.isfinite(v) and v > 0 for v in (fx, fy, cx, cy))
            centred = abs(cx - self.info.width / 2) < self.info.width * 0.25 and \
                abs(cy - self.info.height / 2) < self.info.height * 0.25
            fails += 0 if good else 1
            print(f'[{OK if good else BAD}] intrinsics '
                  f'fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f} '
                  f'({self.info.width}x{self.info.height})')
            if not centred:
                print(f'[{MEH}] principal point is far from the image centre')
            hfov = 2 * math.atan(self.info.width / (2 * fx))
            print(f'       implied horizontal FOV: {math.degrees(hfov):.1f} deg')
            print(f'       camera_info frame_id: "{self.info.header.frame_id}"')

        if self.depth:
            print(f'       depth frame_id: "{self.depth.header.frame_id}", '
                  f'encoding: {self.depth.encoding}')
            enc_ok = self.depth.encoding in ('32FC1', '16UC1')
            fails += 0 if enc_ok else 1
            print(f'[{OK if enc_ok else BAD}] depth encoding is a depth format')
            if self.info and self.depth.header.frame_id != self.info.header.frame_id:
                print(f'[{MEH}] depth and camera_info advertise different frames — '
                      'point clouds built from them will be misplaced')

        if self.depth_stats:
            s = self.depth_stats
            far = float(p('expected_far_clip').value)
            print(f'[{OK if s["valid_ratio"] > 0.05 else BAD}] valid depth pixels: '
                  f'{100 * s["valid_ratio"]:.1f} %')
            print(f'       range: {s["min"]:.2f} .. {s["max"]:.2f} m '
                  f'(median {s["median"]:.2f} m), sensor far clip {far:.1f} m')
            if s['max'] > far * 1.05:
                print(f'[{MEH}] measured depth exceeds the configured far clip')

        # REP-103 optical frame: mandatory for image_geometry / RTAB-Map style code.
        opt = p('optical_frame').value
        base = p('base_frame').value
        try:
            tf = self.tf_buffer.lookup_transform(base, opt, rclpy.time.Time())
            print(f'[{OK}] TF {base} -> {opt} available '
                  f'(t={tf.transform.translation.x:.3f}, '
                  f'{tf.transform.translation.y:.3f}, {tf.transform.translation.z:.3f})')
        except Exception as exc:                       # noqa: BLE001 - report, don't crash
            fails += 1
            print(f'[{BAD}] TF {base} -> {opt} missing: {exc}')
            print('       realsense2_description publishes it only with '
                  'use_nominal_extrinsics:="true"')

        print('===================================')
        print('RESULT:', OK if fails == 0 else f'{BAD} ({fails} problem(s))')


def main():
    rclpy.init()
    node = DepthVerify()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
