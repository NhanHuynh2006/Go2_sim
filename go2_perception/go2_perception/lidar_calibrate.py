#!/usr/bin/env python3
"""Measure the Ouster's mount against the Go2's own L1, and save it.

    ros2 run go2_perception lidar_calibrate      # robot still, in a room with walls

Collects a few seconds of both LiDARs, runs go2_perception.lidar_extrinsic
(floor, then every heading on the walls, then 6-DoF ICP) and writes
``~/go2_maps/ouster_extrinsic.txt``, which ouster_node and lidar_merge load at
start. The robot may be standing or lying: both sensors are rigid to the body,
so the posture cancels out.

Refuses to write a result it does not believe (ICP rmse above 5 cm, under half
of the shared view lining up, or a different mount fitting almost as well) rather than install a mount that would put every obstacle in the
wrong place.
"""

import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

from go2_perception import camera_geometry as cg
from go2_perception.lidar_extrinsic import calibrate


def xyz(msg):
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = raw[:(len(raw) // msg.point_step) * msg.point_step].reshape(-1, msg.point_step)
    off = {f.name: f.offset for f in msg.fields}
    pts = np.stack([rows[:, off[a]:off[a] + 4].copy().view(np.float32).ravel()
                    for a in 'xyz'], 1).astype(np.float64)
    return pts[np.isfinite(pts).all(1)]


class Collect(Node):

    def __init__(self):
        super().__init__('lidar_calibrate')
        self.declare_parameter('seconds', 4.0)
        self.declare_parameter('output', os.path.expanduser('~/go2_maps/ouster_extrinsic.txt'))
        self.declare_parameter('max_rmse_cm', 5.0)
        self.seconds = float(self.get_parameter('seconds').value)
        self.output = str(self.get_parameter('output').value)
        self.max_rmse = float(self.get_parameter('max_rmse_cm').value)
        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.l1, self.os1 = [], []
        self.create_subscription(PointCloud2, '/go2/lidar/points',
                                 lambda m: self.l1.append(xyz(m)), be)
        self.create_subscription(PointCloud2, '/go2/ouster/points',
                                 lambda m: self.os1.append(xyz(m)), be)


def main(args=None):
    from go2_localization.scan_match import R_BASE_LIDAR, T_BASE_LIDAR, outside_body

    rclpy.init(args=args)
    node = Collect()
    log = node.get_logger()
    log.info('collecting %.0f s of L1 and OS1; keep the robot still' % node.seconds)
    start = time.monotonic()
    while rclpy.ok() and time.monotonic() - start < max(node.seconds, 1.0) + 20.0:
        rclpy.spin_once(node, timeout_sec=0.1)
        if (time.monotonic() - start > node.seconds and len(node.l1) >= 20
                and len(node.os1) >= 10):
            break
    code = 1
    try:
        if len(node.l1) < 10 or len(node.os1) < 5:
            raise RuntimeError('not enough data: L1 %d sweeps, OS1 %d frames. Are the bridge '
                               '(--lidar-rate) and ouster_node running?'
                               % (len(node.l1), len(node.os1)))
        l1 = np.vstack(node.l1) @ R_BASE_LIDAR.T + T_BASE_LIDAR
        l1 = l1[outside_body(l1) & (np.linalg.norm(l1, axis=1) < 12.0)]
        l1 = cg.voxel_down(l1, 0.03)
        os1 = np.vstack(node.os1[-10:])
        d = np.linalg.norm(os1, axis=1)
        os1 = cg.voxel_down(os1[(d > 0.6) & (d < 12.0)], 0.03)
        log.info('L1: %d points in base_link, OS1: %d points' % (len(l1), len(os1)))

        r, t, rep = calibrate(l1, os1)
        log.info('floor inliers %s | headings %d (%d in bounds), coarse best %.2f vs runner-up '
                 '%.2f | overlap %.2f of the shared view (%.0f%% shared), rmse %.1f cm'
                 % (rep['floor_inliers'], rep['headings_tried'], rep['headings_in_bounds'],
                    rep['coarse_best'], rep['coarse_runner_up'], rep['overlap'],
                    100 * rep['covered'], rep['icp_rmse_cm']))
        # overlap: within the region both sensors saw, the share of L1 points the
        # OS1 lies within 10 cm of. A plain inlier share cannot be used: the OS1
        # sees 360 degrees and the L1 a cone, so most OS1 points have no partner.
        # margin: how much better the answer is than the best *different* mount.
        margin = rep['coarse_best'] - rep['coarse_runner_up']
        if rep['icp_rmse_cm'] > node.max_rmse or rep['overlap'] < 0.5 or margin < 0.08:
            raise RuntimeError('not saving: the clouds did not line up well enough '
                               '(overlap %.2f, rmse %.1f cm, margin over the next mount %.2f). '
                               'Try a spot with walls and furniture in front of the robot.'
                               % (rep['overlap'], rep['icp_rmse_cm'], margin))
        ext = {k: float(rep[k]) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')}
        os.makedirs(os.path.dirname(node.output), exist_ok=True)
        cg.save_extrinsic(node.output, ext,
                          note='OS1 against L1: overlap %.2f, rmse %.1f cm, coarse %.2f vs %.2f'
                          % (rep['overlap'], rep['icp_rmse_cm'], rep['coarse_best'],
                             rep['coarse_runner_up']),
                          header='base_link -> os_sensor for the Ouster OS1, written by '
                                 'lidar_calibrate')
        log.info('wrote %s: x %.3f y %.3f z %.3f m, roll %.2f pitch %.2f yaw %.2f deg'
                 % (node.output, ext['x'], ext['y'], ext['z'], math.degrees(ext['roll']),
                    math.degrees(ext['pitch']), math.degrees(ext['yaw'])))
        log.info('restart ouster_node and lidar_merge to use it')
        code = 0
    except RuntimeError as exc:
        log.error(str(exc))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
