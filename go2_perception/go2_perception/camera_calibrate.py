#!/usr/bin/env python3
"""Measure where the RealSense is mounted on the Go2, instead of guessing.

    ros2 run go2_perception camera_calibrate     # robot standing still, walls in view

Every obstacle the camera reports goes through this mount, so a wrong one is
not a cosmetic error: a camera assumed 5 cm lower than it is sees the floor two
metres ahead as a 5 cm step, and a few degrees of pitch turns it into a wall.

Six numbers, from two sources, each for what it can actually see:

* **height, roll, pitch** from the floor. The floor is flat and horizontal,
  the Go2 reports its own body height and attitude, and a RANSAC plane through
  the depth image fixes all three exactly -- to under half a degree and a
  centimetre on synthetic floors with realistic noise
  (test_camera_geometry.test_mount_recovered_from_the_floor).
* **x, y, yaw** by matching what the camera sees of the walls against what the
  L1 LiDAR sees of the same walls, both in base_link. A flat floor carries no
  information about these, so they need structure: stand the robot where
  there is a wall or furniture within three metres in front of it.

Writes ``~/go2_maps/camera_extrinsic.txt``; realsense_node and detection_range
load it at start. Run it again whenever the bracket is touched.
"""

import json
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2
from std_msgs.msg import String

from go2_perception import camera_geometry as cg


def roll_pitch(q):
    sinr = 2 * (q.w * q.x + q.y * q.z)
    cosr = 1 - 2 * (q.x * q.x + q.y * q.y)
    sinp = max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))
    return math.atan2(sinr, cosr), math.asin(sinp)


class Calibrate(Node):

    def __init__(self):
        super().__init__('camera_calibrate')
        p = self.declare_parameter
        p('frames', 30)
        p('output', os.path.expanduser('~/go2_maps/camera_extrinsic.txt'))
        p('timeout', 60.0)
        g = lambda k: self.get_parameter(k).value            # noqa: E731
        self.frames = int(g('frames'))
        self.output = str(g('output'))
        self.timeout = float(g('timeout'))

        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.info = None
        self.depths = []
        self.clouds = []
        self.attitudes = []
        self.body_height = None
        self.create_subscription(CameraInfo, '/go2/camera/color/camera_info',
                                 lambda m: setattr(self, 'info', m), be)
        self.create_subscription(Image, '/go2/camera/aligned_depth/image_raw', self.on_depth, be)
        # The merged L1 + Ouster cloud once the Ouster is calibrated: 360 degrees
        # of wall, already in base_link. The L1 alone otherwise.
        self.merged = os.path.exists(os.path.expanduser('~/go2_maps/ouster_extrinsic.txt'))
        self.create_subscription(PointCloud2,
                                 '/go2/lidar/merged' if self.merged else '/go2/lidar/points',
                                 self.on_cloud, be)
        self.create_subscription(Imu, '/go2/imu/data',
                                 lambda m: self.attitudes.append(roll_pitch(m.orientation)), be)
        self.create_subscription(String, '/go2/status', self.on_status, 5)

    def on_depth(self, msg):
        if len(self.depths) < self.frames:
            d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            self.depths.append(d.astype(np.float32) / 1000.0)

    def on_cloud(self, msg):
        if len(self.clouds) < 20:
            from go2_localization.map_localizer import cloud_xyz
            self.clouds.append(cloud_xyz(msg))

    def on_status(self, msg):
        try:
            self.body_height = json.loads(msg.data).get('body_height')
        except ValueError:
            pass

    def ready(self):
        return (self.info is not None and len(self.depths) >= self.frames
                and len(self.clouds) >= 10 and self.body_height and self.attitudes)

    def solve(self):
        log = self.get_logger()
        if self.body_height < 0.2:
            raise RuntimeError('the robot is lying down (body %.2f m); stand it up first'
                               % self.body_height)
        roll, pitch = np.mean(np.array(self.attitudes[-50:]), axis=0)
        k = self.info.k
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]

        # One median depth image: stereo noise averages out, a person walking
        # through a few frames does not survive the median.
        depth = np.median(np.stack(self.depths), axis=0)
        optical = cg.depth_to_optical(depth, fx, fy, cx, cy, stride=2)
        optical = optical[(optical[:, 2] > 0.3) & (optical[:, 2] < 4.0)]
        link = optical @ cg.R_LINK_OPTICAL.T
        # The floor is what is below the camera; keep the lower part of the view.
        below = link[link[:, 2] < np.percentile(link[:, 2], 60)]
        fit = cg.fit_plane(below)
        if fit is None:
            raise RuntimeError('no floor in view: point the camera where it can see the ground')
        normal, offset, inliers = fit
        share = float(inliers.sum()) / len(below)
        if share < 0.3:
            raise RuntimeError('only %.0f%% of the lower view is one plane; is the floor '
                               'in view and clear?' % (100 * share))
        mount = cg.mount_from_floor(normal, offset, self.body_height, roll, pitch)
        # The bracket holds the camera looking forward, at most tilted down a
        # little. A plane that implies a camera on its side is not the floor: it
        # is whatever stands close in front of the lens (a bag, a chair) and
        # filled the lower view. Writing it would turn every obstacle sideways.
        if abs(mount['roll']) > math.radians(20) or abs(mount['pitch']) > math.radians(45):
            raise RuntimeError('the plane found implies roll %.0f deg, pitch %.0f deg: that is '
                               'not the floor. Clear 2 m in front of the camera so it sees open '
                               'floor, then run again' % (math.degrees(mount['roll']),
                                                         math.degrees(mount['pitch'])))
        ext = dict(cg.DEFAULT_EXTRINSIC)
        ext.update(mount)
        log.info('from the floor (%d%% of the lower view): z %.3f m, roll %.2f deg, '
                 'pitch %.2f deg' % (100 * share, ext['z'], math.degrees(ext['roll']),
                                     math.degrees(ext['pitch'])))

        note = ('floor: %d%% plane inliers, body height %.3f m, robot roll %.2f pitch %.2f deg'
                % (100 * share, self.body_height, math.degrees(roll), math.degrees(pitch)))
        try:
            ext, extra = self.solve_planar(ext, optical, roll, pitch)
            note += '\n' + extra
        except RuntimeError as exc:
            log.warning('x, y, yaw left at the default guess: %s' % exc)
            note += '\nx, y, yaw NOT measured: %s' % exc
        return ext, note

    def solve_planar(self, ext, optical, roll, pitch):
        """x, y, yaw from the walls both sensors can see."""
        from go2_localization.scan_match import (R_BASE_LIDAR, T_BASE_LIDAR, PlanarMap,
                                                 match, outside_body, se2, se2_params)
        lidar = np.vstack(self.clouds)
        lidar = lidar[np.isfinite(lidar).all(1)]
        if not self.merged:
            lidar = lidar @ R_BASE_LIDAR.T + T_BASE_LIDAR
        lidar = cg.level(lidar, roll, pitch)
        lidar = lidar[outside_body(lidar)]
        floor_z = -float(self.body_height)
        target = PlanarMap(lidar, floor_z, band=(0.15, 1.2))
        if len(target) < 50:
            raise RuntimeError('the LiDAR sees too little structure nearby')

        base = cg.level(cg.optical_to_base(optical, ext), roll, pitch)
        h = base[:, 2] - floor_z
        source = base[(h > 0.15) & (h < 1.2)][:, :2]
        source = cg.voxel_down(np.column_stack([source, np.zeros(len(source))]), 0.05)[:, :2]
        if len(source) < 80:
            raise RuntimeError('the camera sees too little structure: stand the robot facing '
                               'a wall or furniture within 3 m')
        init = np.eye(3)
        m, score, fitness, rmse = match(target, source, init, np.array([ext['x'], 0.0]),
                                        search_xy=0.25, search_yaw=math.radians(15))
        if fitness < 0.5:
            raise RuntimeError('walls did not line up (fitness %.2f)' % fitness)
        dx, dy, dyaw = se2_params(m)
        # A correction near the edge of the search window is the matcher
        # sliding along a wall, not a measurement: on 2026-09-15 it put the
        # camera 21 cm to the side of a head-mounted bracket.
        if math.hypot(dx, dy) > 0.15:
            raise RuntimeError('walls matched only %.2f m away from the expected mount '
                               '(%+.3f %+.3f m, fitness %.2f): ambiguous, not used'
                               % (math.hypot(dx, dy), dx, dy, fitness))
        # The correction applies to camera points already placed at (x, y, yaw);
        # compose it into the mount.
        placed = se2(ext['x'], ext['y'], ext['yaw'])
        x, y, yaw = se2_params(m @ placed)
        ext.update(x=x, y=y, yaw=yaw)
        return ext, ('walls: fitness %.2f, rmse %.1f cm, correction %+.3f %+.3f m %+.2f deg'
                     % (fitness, 100 * rmse, dx, dy, math.degrees(dyaw)))


def main(args=None):
    rclpy.init(args=args)
    node = Calibrate()
    log = node.get_logger()
    log.info('collecting %d depth frames and 10 LiDAR sweeps; keep the robot still'
             % node.frames)
    start = time.monotonic()
    code = 0
    try:
        while rclpy.ok() and not node.ready():
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() - start > node.timeout:
                raise RuntimeError(
                    'timed out: camera frames %d/%d, LiDAR %d/10, body height %s. Are '
                    'realsense_node and the bridge running?' % (
                        len(node.depths), node.frames, len(node.clouds), node.body_height))
        ext, note = node.solve()
        os.makedirs(os.path.dirname(node.output), exist_ok=True)
        cg.save_extrinsic(node.output, ext, note)
        log.info('wrote %s: x %.3f y %.3f z %.3f m, roll %.2f pitch %.2f yaw %.2f deg'
                 % (node.output, ext['x'], ext['y'], ext['z'], math.degrees(ext['roll']),
                    math.degrees(ext['pitch']), math.degrees(ext['yaw'])))
        log.info('restart realsense_node and detection_range to use it')
    except RuntimeError as exc:
        log.error(str(exc))
        code = 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
