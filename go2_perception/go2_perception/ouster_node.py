#!/usr/bin/env python3
"""The Ouster OS1 on the Go2, as ROS topics, with no SDK.

    ros2 run go2_perception ouster_node --ros-args -p sensor_ip:=192.168.123.40

Runs on the robot's Orin. ``ouster-sdk`` would not install there (pip on
Ubuntu 20.04 crashed resolving it), and the packet format is small enough to
read directly; this decoder was checked against a live OS1-32 frame -- walls
and furniture where they are, 14.6k valid points of 32k, 0.54-10 m.

The sensor has to be configured to send here first (done once over its HTTP
API, and persistent): static IP 192.168.123.40/24 on the Go2's LAN, udp_dest
192.168.123.18 (the Orin), lidar 7502, IMU 7503, 1024x10, profile
RNG19_RFL8_SIG16_NIR16. See docs/RUN.md 6.6.

Topics:

* ``/go2/ouster/points``      full frame, os_sensor frame: x y z intensity ring.
  Robot-side consumers only -- ~290 kB at 10 Hz.
* ``/go2/ouster/points_viz``  voxelised, 2 Hz, for the operator's twin.
* ``/go2/ouster/obstacles``   base_link, levelled with the Go2's IMU, cut to the
  body's height band, for the planner (same contract as the camera's).
* ``/go2/ouster/imu``         the sensor's own IMU.
* ``/go2/ouster/status``      JSON: link, packet and frame rates, sensor model.

Power: on 2026-09-13 the Orin's system SSD dropped off PCIe every time this
sensor drew its power from the robot's shared supply. Feed it from its own
converter; see RUN.md 6.6.
"""

import array
import json
import math
import os
import socket
import struct
import threading
import time
import urllib.request

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from go2_perception import camera_geometry as cg

PACKET_HEADER = 32
COLUMN_HEADER = 12
CHANNEL_BYTES = 12          # RNG19_RFL8_SIG16_NIR16
RANGE_MASK = 0x7FFFF

# Unknown until measured on this robot; overridden by ouster_extrinsic.txt.
DEFAULT_MOUNT = {'x': 0.10, 'y': 0.0, 'z': 0.15, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}


def fetch(ip, path, timeout=3.0):
    with urllib.request.urlopen('http://%s/api/v1/%s' % (ip, path), timeout=timeout) as r:
        return json.loads(r.read().decode())


class Geometry:
    """Per-pixel ray directions and offsets, from the sensor's own intrinsics."""

    def __init__(self, beams, fmt, lidar_intr):
        self.W = int(fmt['columns_per_frame'])
        self.H = int(fmt['pixels_per_column'])
        self.C = int(fmt['columns_per_packet'])
        alt = np.radians(np.asarray(beams['beam_altitude_angles'], float))
        az = np.radians(np.asarray(beams['beam_azimuth_angles'], float))
        n = float(beams['lidar_origin_to_beam_origin_mm']) / 1000.0
        theta = 2.0 * np.pi * (1.0 - np.arange(self.W) / self.W)
        ang = theta[None, :] - az[:, None]
        # (H, W, 3): unit ray and the beam origin's offset from the lidar origin
        self.dirs = np.stack([np.cos(ang) * np.cos(alt[:, None]),
                              np.sin(ang) * np.cos(alt[:, None]),
                              np.broadcast_to(np.sin(alt[:, None]), ang.shape)], -1)
        self.offs = np.stack([n * np.cos(theta)[None, :] - n * self.dirs[..., 0],
                              n * np.sin(theta)[None, :] - n * self.dirs[..., 1],
                              -n * self.dirs[..., 2]], -1)
        t = np.asarray(lidar_intr.get('lidar_to_sensor_transform',
                                      [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]),
                       float).reshape(4, 4)
        self.rot = t[:3, :3]
        self.trans = t[:3, 3] / 1000.0
        self.ring = np.repeat(np.arange(self.H, dtype=np.uint16)[:, None], self.W, 1)

    def xyz(self, ranges_m):
        pts = self.dirs * ranges_m[..., None] + self.offs
        return pts @ self.rot.T + self.trans


class OusterNode(Node):

    def __init__(self):
        super().__init__('ouster_node')
        p = self.declare_parameter
        p('sensor_ip', '192.168.123.40')
        p('lidar_port', 7502)
        p('imu_port', 7503)
        p('frame_id', 'os_sensor')
        p('extrinsic_file', os.path.expanduser('~/go2_maps/ouster_extrinsic.txt'))
        p('imu_topic_robot', '/go2/imu/data')
        p('min_range', 0.3)                 # m: its own housing, and the robot's back
        p('viz_rate', 2.0)
        p('viz_voxel', 0.08)
        p('obstacle_z_low', -0.15)
        p('obstacle_z_high', 0.50)
        p('obstacle_min_range', 0.45)       # m: the Go2's own body in base_link
        p('obstacle_max_range', 6.0)
        p('obstacle_voxel', 0.06)

        g = lambda k: self.get_parameter(k).value            # noqa: E731
        self.ip = str(g('sensor_ip'))
        self.lidar_port, self.imu_port = int(g('lidar_port')), int(g('imu_port'))
        self.frame = str(g('frame_id'))
        self.min_range = float(g('min_range'))
        self.viz_period = 1.0 / max(0.1, float(g('viz_rate')))
        self.viz_voxel = float(g('viz_voxel'))
        self.band = (float(g('obstacle_z_low')), float(g('obstacle_z_high')))
        self.ob_range = (float(g('obstacle_min_range')), float(g('obstacle_max_range')))
        self.ob_voxel = float(g('obstacle_voxel'))

        mount_file = str(g('extrinsic_file'))
        self.mount = dict(DEFAULT_MOUNT)
        calibrated = cg.load_extrinsic(mount_file)
        if calibrated['calibrated']:
            self.mount = {k: calibrated[k] for k in DEFAULT_MOUNT}
        self.mount_calibrated = bool(calibrated['calibrated'])
        self.attitude = (0.0, 0.0)

        be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub_points = self.create_publisher(PointCloud2, '/go2/ouster/points', be)
        self.pub_viz = self.create_publisher(PointCloud2, '/go2/ouster/points_viz', be)
        self.pub_obst = self.create_publisher(PointCloud2, '/go2/ouster/obstacles', be)
        self.pub_imu = self.create_publisher(Imu, '/go2/ouster/imu', 50)
        self.pub_status = self.create_publisher(String, '/go2/ouster/status', 1)
        self.create_subscription(Imu, str(g('imu_topic_robot')), self.on_robot_imu, be)

        self.tf_static = StaticTransformBroadcaster(self)
        self.publish_mount()

        self.geometry = None
        self.info = {}
        self.state = {'connected': False, 'error': None, 'points': 0}
        self.counts = {'packets': 0, 'frames': 0, 'imu': 0}
        self.rates = {}
        self.last_counts = dict(self.counts)
        self.last_rate_t = time.monotonic()
        self.last_viz = 0.0
        self.running = True
        threading.Thread(target=self.lidar_loop, daemon=True).start()
        threading.Thread(target=self.imu_loop, daemon=True).start()
        self.create_timer(1.0, self.publish_status)

    # -- setup -------------------------------------------------------------
    def publish_mount(self):
        r = cg.rpy_matrix(self.mount['roll'], self.mount['pitch'], self.mount['yaw'])
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = 'base_link', self.frame
        msg.transform.translation.x = float(self.mount['x'])
        msg.transform.translation.y = float(self.mount['y'])
        msg.transform.translation.z = float(self.mount['z'])
        x, y, z, w = cg.quaternion_from_matrix(r)
        msg.transform.rotation.x, msg.transform.rotation.y = x, y
        msg.transform.rotation.z, msg.transform.rotation.w = z, w
        self.tf_static.sendTransform([msg])

    def load_metadata(self):
        info = fetch(self.ip, 'sensor/metadata/sensor_info')
        fmt = fetch(self.ip, 'sensor/metadata/lidar_data_format')
        if fmt.get('udp_profile_lidar') != 'RNG19_RFL8_SIG16_NIR16':
            raise RuntimeError('unsupported lidar profile %s' % fmt.get('udp_profile_lidar'))
        beams = fetch(self.ip, 'sensor/metadata/beam_intrinsics')
        intr = fetch(self.ip, 'sensor/metadata/lidar_intrinsics')
        self.geometry = Geometry(beams, fmt, intr)
        self.info = {'model': info.get('prod_line'), 'serial': info.get('prod_sn'),
                     'firmware': info.get('build_rev'),
                     'mode': '%dx%d' % (self.geometry.W, self.geometry.H)}
        self.get_logger().info('OS1 %s sn %s fw %s, %d beams x %d columns, mount %s'
                               % (self.info['model'], self.info['serial'],
                                  self.info['firmware'], self.geometry.H, self.geometry.W,
                                  'calibrated' if self.mount_calibrated
                                  else 'NOT calibrated (default guess)'))

    def on_robot_imu(self, msg):
        q = msg.orientation
        sinr = 2 * (q.w * q.x + q.y * q.z)
        cosr = 1 - 2 * (q.x * q.x + q.y * q.y)
        sinp = max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))
        self.attitude = (math.atan2(sinr, cosr), math.asin(sinp))

    # -- lidar -------------------------------------------------------------
    def lidar_loop(self):
        while self.running and rclpy.ok():
            try:
                if self.geometry is None:
                    self.load_metadata()
                self.receive()
            except Exception as exc:                          # noqa: BLE001
                self.state.update(connected=False, error=str(exc))
                self.get_logger().warning('ouster: %s; retrying' % exc,
                                          throttle_duration_sec=20)
                time.sleep(3.0)

    def receive(self):
        geo = self.geometry
        H, W, C = geo.H, geo.W, geo.C
        col_bytes = COLUMN_HEADER + H * CHANNEL_BYTES
        need = PACKET_HEADER + C * col_bytes
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
        # Rebinding after a restart, or while this node's own reader thread
        # still holds the port for a moment, otherwise fails with EADDRINUSE
        # and the retry loop never gets in (seen 2026-09-16: the cloud kept
        # coming, the IMU never started).
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(('0.0.0.0', self.lidar_port))
        sock.settimeout(2.0)
        ranges = np.zeros((H, W), np.float32)
        refl = np.zeros((H, W), np.float32)
        current = None
        try:
            while self.running and rclpy.ok():
                try:
                    pkt = sock.recv(65536)
                except socket.timeout:
                    self.state.update(connected=False, error='no lidar packets for 2 s')
                    continue
                if len(pkt) < need:
                    continue
                self.counts['packets'] += 1
                frame_id = struct.unpack_from('<H', pkt, 2)[0]
                if current is None:
                    current = frame_id
                if frame_id != current:
                    self.emit(ranges, refl)
                    ranges[:] = 0.0
                    current = frame_id
                cols = np.frombuffer(pkt, np.uint8, C * col_bytes, PACKET_HEADER)
                cols = cols.reshape(C, col_bytes)
                mids = cols[:, 8:10].copy().view('<u2').ravel()
                ok = mids < W
                block = cols[:, COLUMN_HEADER:].reshape(C, H, CHANNEL_BYTES)
                rng = (block[:, :, 0:4].copy().view('<u4')[..., 0] & RANGE_MASK)
                ranges[:, mids[ok]] = rng[ok].T.astype(np.float32) / 1000.0
                refl[:, mids[ok]] = block[ok, :, 4].T
                self.state.update(connected=True, error=None)
        finally:
            sock.close()

    def emit(self, ranges, refl):
        geo = self.geometry
        valid = ranges > self.min_range
        if not valid.any():
            return
        pts = geo.xyz(ranges)[valid].astype(np.float32)
        inten = refl[valid].astype(np.float32)
        ring = geo.ring[valid]
        stamp = self.get_clock().now().to_msg()
        self.counts['frames'] += 1
        self.state['points'] = int(len(pts))
        self.pub_points.publish(self.full_cloud(pts, inten, ring, stamp))

        now = time.monotonic()
        if now - self.last_viz >= self.viz_period:
            self.last_viz = now
            self.pub_viz.publish(self.xyz_cloud(cg.voxel_down(pts, self.viz_voxel),
                                                stamp, self.frame))

        # the planner's band, in base_link and levelled
        r, t = cg.rpy_matrix(self.mount['roll'], self.mount['pitch'], self.mount['yaw']), \
            np.array([self.mount['x'], self.mount['y'], self.mount['z']])
        base = cg.level(pts.astype(np.float64) @ r.T + t, *self.attitude)
        obst = cg.obstacle_points(base, self.band[0], self.band[1], self.ob_range[0],
                                  self.ob_range[1], self.ob_voxel)
        self.pub_obst.publish(self.xyz_cloud(obst, stamp, 'base_link'))

    @staticmethod
    def xyz_cloud(pts, stamp, frame):
        pts = np.asarray(pts, np.float32).reshape(-1, 3)
        msg = PointCloud2()
        msg.header.stamp, msg.header.frame_id = stamp, frame
        msg.height, msg.width = 1, len(pts)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        msg.is_bigendian, msg.is_dense = False, True
        msg.point_step, msg.row_step = 12, 12 * len(pts)
        # array.array, not bytes: Foxy validates a bytes assignment element by element.
        msg.data = array.array('B', pts.tobytes())
        return msg

    def full_cloud(self, pts, inten, ring, stamp):
        rec = np.zeros(len(pts), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                        ('intensity', '<f4'), ('ring', '<u2'), ('pad', '<u2')])
        rec['x'], rec['y'], rec['z'] = pts[:, 0], pts[:, 1], pts[:, 2]
        rec['intensity'], rec['ring'] = inten, ring
        msg = PointCloud2()
        msg.header.stamp, msg.header.frame_id = stamp, self.frame
        msg.height, msg.width = 1, len(pts)
        msg.fields = [PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                      PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                      PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                      PointField(name='intensity', offset=12, datatype=PointField.FLOAT32,
                                 count=1),
                      PointField(name='ring', offset=16, datatype=PointField.UINT16, count=1)]
        msg.is_bigendian, msg.is_dense = False, True
        msg.point_step, msg.row_step = 20, 20 * len(pts)
        msg.data = array.array('B', rec.tobytes())
        return msg

    # -- imu ---------------------------------------------------------------
    def imu_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(('0.0.0.0', self.imu_port))
        sock.settimeout(2.0)
        while self.running and rclpy.ok():
            try:
                pkt = sock.recv(2048)
            except socket.timeout:
                continue
            if len(pkt) < 48:
                continue
            # LEGACY IMU packet: 3 x uint64 timestamps, accel xyz (g), gyro xyz (deg/s)
            ax, ay, az, gx, gy, gz = struct.unpack_from('<6f', pkt, 24)
            msg = Imu()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame
            msg.orientation_covariance[0] = -1.0
            msg.linear_acceleration.x = ax * 9.80665
            msg.linear_acceleration.y = ay * 9.80665
            msg.linear_acceleration.z = az * 9.80665
            msg.angular_velocity.x = math.radians(gx)
            msg.angular_velocity.y = math.radians(gy)
            msg.angular_velocity.z = math.radians(gz)
            for i in (0, 4, 8):
                msg.angular_velocity_covariance[i] = 0.01 ** 2
                msg.linear_acceleration_covariance[i] = 0.1 ** 2
            self.pub_imu.publish(msg)
            self.counts['imu'] += 1

    # -- status ------------------------------------------------------------
    def publish_status(self):
        now = time.monotonic()
        dt = max(1e-3, now - self.last_rate_t)
        self.rates = {k: round((self.counts[k] - self.last_counts[k]) / dt, 1)
                      for k in self.counts}
        self.last_counts, self.last_rate_t = dict(self.counts), now
        status = dict(self.state)
        status.update(self.info)
        status.update(rates_hz=self.rates, sensor_ip=self.ip,
                      mount=self.mount, mount_calibrated=self.mount_calibrated)
        self.pub_status.publish(String(data=json.dumps(status)))

    def destroy_node(self):
        self.running = False
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OusterNode()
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
