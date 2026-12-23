#!/usr/bin/env python3
"""The RealSense D435i on the real Go2, as the ROS topics the rest of the stack uses.

    ros2 run go2_perception realsense_node

Runs on the robot's Orin. It talks to the camera through pyrealsense2 rather
than the realsense2_camera package, for one measured reason: the pip wheel
carries librealsense built on the RSUSB backend, which reads the D435i's IMU
over libusb without the patched kernel modules that the V4L backend needs on
Jetson L4T. The IMU is half of why this camera is here.

What it publishes, and who each topic is for:

* ``/go2/camera/color/image_raw`` + ``camera_info`` -- the detector, on the
  robot. Full rate, uncompressed; never subscribe to it over Wi-Fi.
* ``/go2/camera/aligned_depth/image_raw`` -- depth registered to the colour
  image, so a detection box can read the range of what it boxed.
* ``/go2/camera/obstacles`` -- the depth image reduced to the few hundred
  points a walking robot must avoid, in base_link: levelled with the Go2's own
  IMU, cut to the body's height band, voxelised. This is what the tour driver
  fuses with the LiDAR and the terrain map. A few kilobytes.
* ``/go2/camera/imu`` -- gyro and accelerometer as one sensor_msgs/Imu, for
  the EKF.
* ``/go2/camera/color/image_raw/compressed`` -- a small JPEG at a low rate,
  for the operator's twin. This is the only image meant to cross Wi-Fi; one raw
  frame is a third of a megabyte and the link has been saturated before.
* ``/go2/camera/status`` -- JSON: connected or not, measured rates, depth fill,
  sensor temperature, the mount in use and whether it was calibrated.

If no camera is present the node stays up, says so in the status, and keeps
looking every few seconds; if the camera drops out mid-run it restarts the
pipeline. A USB camera on a walking robot will do both.
"""

# array.array, not bytes: on Foxy, assigning bytes to a uint8[] message field
# validates every element in Python -- measured 182 ms for one 640x480 colour
# image, against 0.2 ms for array.array. It held the camera to 3 Hz.
import array
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from go2_perception import camera_geometry as cg


def roll_pitch(q):
    sinr = 2 * (q.w * q.x + q.y * q.z)
    cosr = 1 - 2 * (q.x * q.x + q.y * q.y)
    sinp = max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))
    return math.atan2(sinr, cosr), math.asin(sinp)


class Rate:
    """Messages per second over the last few seconds."""

    def __init__(self, window=3.0):
        self.window = window
        self.stamps = []

    def tick(self):
        now = time.monotonic()
        self.stamps.append(now)
        while self.stamps and self.stamps[0] < now - self.window:
            self.stamps.pop(0)

    def hz(self):
        now = time.monotonic()
        while self.stamps and self.stamps[0] < now - self.window:
            self.stamps.pop(0)
        return round(len(self.stamps) / self.window, 1)


class RealSenseNode(Node):

    def __init__(self):
        super().__init__('realsense_node')
        p = self.declare_parameter
        p('serial', '')
        p('width', 640)
        p('height', 480)
        p('fps', 15)                     # colour and depth; enough for 5 Hz YOLO
        p('enable_imu', True)
        p('extrinsic_file', os.path.expanduser('~/go2_maps/camera_extrinsic.txt'))
        p('imu_topic_robot', '/go2/imu/data')   # the Go2's own IMU, for levelling
        p('obstacle_stride', 4)          # depth pixels per obstacle sample
        p('obstacle_z_low', -0.15)       # m in levelled base_link: above what it steps over
        p('obstacle_z_high', 0.50)
        p('obstacle_min_range', 0.25)    # m: the D435i's near limit, and the body
        p('obstacle_max_range', 3.0)     # m: stereo depth error grows as range squared
        p('obstacle_voxel', 0.05)
        p('preview_rate', 5.0)           # Hz of the JPEG sent to the twin
        p('preview_width', 424)
        p('jpeg_quality', 60)
        p('retry_every', 3.0)            # s between attempts when no camera

        g = lambda k: self.get_parameter(k).value            # noqa: E731
        self.serial = str(g('serial'))
        self.width, self.height, self.fps = int(g('width')), int(g('height')), int(g('fps'))
        self.enable_imu = bool(g('enable_imu'))
        self.extrinsic_file = str(g('extrinsic_file'))
        self.stride = int(g('obstacle_stride'))
        self.band = (float(g('obstacle_z_low')), float(g('obstacle_z_high')))
        self.ranges = (float(g('obstacle_min_range')), float(g('obstacle_max_range')))
        self.voxel = float(g('obstacle_voxel'))
        self.preview_period = 1.0 / max(0.1, float(g('preview_rate')))
        self.preview_width = int(g('preview_width'))
        self.jpeg_quality = int(g('jpeg_quality'))
        self.retry_every = float(g('retry_every'))

        self.extrinsic = cg.load_extrinsic(self.extrinsic_file)
        self.attitude = (0.0, 0.0)

        best_effort = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub_color = self.create_publisher(Image, '/go2/camera/color/image_raw', best_effort)
        self.pub_info = self.create_publisher(CameraInfo, '/go2/camera/color/camera_info',
                                              best_effort)
        self.pub_depth = self.create_publisher(Image, '/go2/camera/aligned_depth/image_raw',
                                               best_effort)
        self.pub_preview = self.create_publisher(
            CompressedImage, '/go2/camera/color/image_raw/compressed', best_effort)
        self.pub_obstacles = self.create_publisher(PointCloud2, '/go2/camera/obstacles',
                                                   best_effort)
        self.pub_imu = self.create_publisher(Imu, '/go2/camera/imu', 50)
        self.pub_status = self.create_publisher(String, '/go2/camera/status', 1)
        self.create_subscription(Imu, str(g('imu_topic_robot')), self.on_robot_imu,
                                 best_effort)

        self.tf_static = StaticTransformBroadcaster(self)
        self.publish_mount()

        self.rates = {k: Rate() for k in ('color', 'depth', 'gyro', 'accel', 'obstacles')}
        self.state = {'connected': False, 'device': None, 'firmware': None,
                      'error': None, 'depth_fill': None, 'temperature_c': None,
                      'obstacle_points': 0}
        self.accel = None
        self.last_preview = 0.0
        self.running = True
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()
        self.create_timer(1.0, self.publish_status)

    # -- the mount --------------------------------------------------------
    def publish_mount(self):
        """base_link -> camera_link -> the optical frames, all static."""
        r, t = cg.extrinsic_matrices(self.extrinsic)
        stamp = self.get_clock().now().to_msg()
        transforms = [self.transform(stamp, 'base_link', 'camera_link', t, r)]
        optical = cg.R_LINK_OPTICAL
        for child in ('camera_color_optical_frame', 'camera_depth_optical_frame',
                      'camera_imu_optical_frame'):
            transforms.append(self.transform(stamp, 'camera_link', child,
                                             np.zeros(3), optical))
        self.tf_static.sendTransform(transforms)

    @staticmethod
    def transform(stamp, parent, child, translation, rotation):
        msg = TransformStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = parent
        msg.child_frame_id = child
        msg.transform.translation.x, msg.transform.translation.y, \
            msg.transform.translation.z = (float(v) for v in translation)
        x, y, z, w = cg.quaternion_from_matrix(rotation)
        msg.transform.rotation.x, msg.transform.rotation.y = x, y
        msg.transform.rotation.z, msg.transform.rotation.w = z, w
        return msg

    def on_robot_imu(self, msg):
        self.attitude = roll_pitch(msg.orientation)

    # -- the camera loop, on its own thread -------------------------------
    def run(self):
        try:
            import pyrealsense2 as rs
        except ImportError:
            self.state['error'] = 'pyrealsense2 is not installed (pip3 install pyrealsense2)'
            self.get_logger().error(self.state['error'])
            return
        while self.running and rclpy.ok():
            try:
                self.stream(rs)
            except Exception as exc:                          # noqa: BLE001
                self.state['connected'] = False
                self.state['error'] = str(exc)
                self.get_logger().warning('camera: %s; retrying in %.0f s'
                                          % (exc, self.retry_every), throttle_duration_sec=30)
            time.sleep(self.retry_every)

    def stream(self, rs):
        ctx = rs.context()
        devices = [d for d in ctx.query_devices()
                   if not self.serial or d.get_info(rs.camera_info.serial_number) == self.serial]
        if not devices:
            self.state['connected'] = False
            self.state['error'] = 'no RealSense on USB'
            return
        dev = devices[0]
        serial = dev.get_info(rs.camera_info.serial_number)
        self.state['device'] = '%s (%s)' % (dev.get_info(rs.camera_info.name), serial)
        self.state['firmware'] = dev.get_info(rs.camera_info.firmware_version)
        try:
            # 2.1 on the Go2's dock port as mounted on 2026-09-13: colour and
            # depth still run at 640x480@15, but it is worth seeing at a glance.
            self.state['usb'] = dev.get_info(rs.camera_info.usb_type_descriptor)
        except Exception:                                      # noqa: BLE001
            self.state['usb'] = None

        video = rs.pipeline(ctx)
        cfg = rs.config()
        cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
        cfg.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)
        profile = video.start(cfg)

        # The motion module, opened as a sensor rather than as a second
        # pipeline. A pipeline works on USB 3, but on the Go2's dock the camera
        # enumerates as USB 2.1, and there a second pipeline on the same device
        # started without error and then delivered nothing: gyro and accel both
        # sat at 0 Hz for as long as the colour stream ran (2026-09-16). Opening
        # the sensor directly takes the same frames with no pipeline to compete
        # with the video one.
        motion = self.start_motion(dev, rs)

        depth_sensor = profile.get_device().first_depth_sensor()
        depth_scale = depth_sensor.get_depth_scale()
        align = rs.align(rs.stream.color)
        # Stereo depth straight off the sensor is speckled at the edges of
        # things; these are librealsense's own filters, run in C.
        spatial = rs.spatial_filter()
        temporal = rs.temporal_filter()
        intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        info = self.camera_info(intr)

        self.state.update(connected=True, error=None)
        self.get_logger().info('camera up: %s, firmware %s, %dx%d @ %d Hz, IMU %s, mount %s'
                               % (self.state['device'], self.state['firmware'], self.width,
                                  self.height, self.fps, 'on' if motion else 'off',
                                  'calibrated' if self.extrinsic['calibrated']
                                  else 'NOT calibrated (default guess)'))
        try:
            while self.running and rclpy.ok():
                frames = video.wait_for_frames(3000)
                frames = align.process(frames)
                color = frames.get_color_frame()
                depth = frames.get_depth_frame()
                if not color or not depth:
                    continue
                # temporal only: the spatial filter cost 23 ms a frame, and the
                # obstacle band is voxelised afterwards anyway.
                depth = temporal.process(depth)
                stamp = self.get_clock().now().to_msg()
                self.process_frames(np.asanyarray(color.get_data()),
                            np.asanyarray(depth.get_data()), depth_scale, intr, info, stamp)
                try:
                    if depth_sensor.supports(rs.option.asic_temperature):
                        self.state['temperature_c'] = round(
                            depth_sensor.get_option(rs.option.asic_temperature), 1)
                except Exception:                              # noqa: BLE001
                    pass
        finally:
            video.stop()
            if motion is not None:
                try:
                    motion.stop()
                    motion.close()
                except Exception:                              # noqa: BLE001
                    pass
            self.state['connected'] = False

    def start_motion(self, dev, rs):
        """Open the D435i's IMU and stream it into on_motion. None if there is
        none, it is switched off, or it refuses to start."""
        if not self.enable_imu:
            return None
        sensor = next((s for s in dev.query_sensors()
                       if s.get_info(rs.camera_info.name) == 'Motion Module'), None)
        if sensor is None:
            self.get_logger().warning('this camera has no IMU')
            return None
        # The D435i's IMU needs USB 3. On the Go2's dock this camera enumerates
        # as USB 2.1, and there the motion module opens, reports its profiles
        # (accel 100/200, gyro 200/400 Hz) and then delivers nothing at all --
        # measured on 2026-09-16 with the video streams stopped, so it is not
        # bandwidth. Say so once instead of publishing an IMU topic that never
        # ticks: the EKF then fuses the body and Ouster gyros only.
        usb = str(self.state.get('usb', ''))
        if usb.startswith('2'):
            self.get_logger().warning(
                'camera is on USB %s: the D435i IMU only streams on USB 3, so /go2/camera/imu '
                'will stay silent. Use a USB 3 cable and a blue port to fuse it.' % usb)
            return None
        wanted = {rs.stream.accel: 100, rs.stream.gyro: 200}
        chosen = []
        for stream, hz in wanted.items():
            options = [p for p in sensor.get_stream_profiles() if p.stream_type() == stream]
            if not options:
                continue
            # the advertised rate nearest the one we want: firmware 5.15 offers
            # 100/200, older ones 63/250, and asking for a rate a camera does
            # not have fails the whole open with "Couldn't resolve requests".
            chosen.append(min(options, key=lambda p: abs(p.fps() - hz)))
        if len(chosen) < 2:
            self.get_logger().warning('the IMU offers %d of the 2 streams; not starting it'
                                      % len(chosen))
            return None
        try:
            sensor.open(chosen)
            sensor.start(self.on_motion)
        except Exception as exc:                               # noqa: BLE001
            self.get_logger().warning('IMU did not start: %r' % (exc,))
            return None
        self.get_logger().info('IMU: %s' % ', '.join('%s %d Hz' % (p.stream_name(), p.fps())
                                                     for p in chosen))
        return sensor

    # -- per frame --------------------------------------------------------
    def camera_info(self, intr):
        msg = CameraInfo()
        msg.header.frame_id = 'camera_color_optical_frame'
        msg.width, msg.height = intr.width, intr.height
        msg.distortion_model = 'plumb_bob'
        msg.d = [float(c) for c in list(intr.coeffs)[:5]]
        msg.k = [intr.fx, 0.0, intr.ppx, 0.0, intr.fy, intr.ppy, 0.0, 0.0, 1.0]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [intr.fx, 0.0, intr.ppx, 0.0, 0.0, intr.fy, intr.ppy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return msg

    # Not called "handle": on Foxy, rclpy's Node.__init__ does `with self.handle`
    # on its own internal handle, and a method of that name shadows it -- the
    # node died at construction with "AttributeError: __enter__".
    def process_frames(self, color, depth_raw, depth_scale, intr, info, stamp):
        info.header.stamp = stamp
        self.pub_info.publish(info)

        img = Image()
        img.header.stamp, img.header.frame_id = stamp, 'camera_color_optical_frame'
        img.height, img.width = color.shape[:2]
        img.encoding, img.step = 'bgr8', 3 * color.shape[1]
        img.data = array.array('B', color.tobytes())
        self.pub_color.publish(img)
        self.rates['color'].tick()

        dimg = Image()
        dimg.header.stamp, dimg.header.frame_id = stamp, 'camera_color_optical_frame'
        dimg.height, dimg.width = depth_raw.shape[:2]
        dimg.encoding, dimg.step = '16UC1', 2 * depth_raw.shape[1]
        dimg.data = array.array('B', depth_raw.astype(np.uint16).tobytes())
        self.pub_depth.publish(dimg)
        self.rates['depth'].tick()

        depth_m = depth_raw.astype(np.float32) * depth_scale
        self.state['depth_fill'] = round(float((depth_raw > 0).mean()), 2)
        pts = cg.depth_to_optical(depth_m, intr.fx, intr.fy, intr.ppx, intr.ppy,
                                  stride=self.stride)
        base = cg.level(cg.optical_to_base(pts, self.extrinsic), *self.attitude)
        obstacles = cg.obstacle_points(base, self.band[0], self.band[1],
                                       self.ranges[0], self.ranges[1], self.voxel)
        self.state['obstacle_points'] = int(len(obstacles))
        self.pub_obstacles.publish(self.cloud(obstacles, stamp))
        self.rates['obstacles'].tick()

        now = time.monotonic()
        if now - self.last_preview >= self.preview_period:
            self.last_preview = now
            self.publish_preview(color, stamp)

    def publish_preview(self, color, stamp):
        try:
            import cv2
        except ImportError:
            return
        scale = self.preview_width / float(color.shape[1])
        small = cv2.resize(color, (self.preview_width, int(color.shape[0] * scale)))
        ok, jpeg = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if not ok:
            return
        msg = CompressedImage()
        msg.header.stamp, msg.header.frame_id = stamp, 'camera_color_optical_frame'
        msg.format = 'jpeg'
        msg.data = array.array('B', jpeg.tobytes())
        self.pub_preview.publish(msg)

    @staticmethod
    def cloud(points, stamp):
        msg = PointCloud2()
        msg.header.stamp, msg.header.frame_id = stamp, 'base_link'
        pts = np.asarray(points, np.float32).reshape(-1, 3)
        msg.height, msg.width = 1, len(pts)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        msg.is_bigendian, msg.is_dense = False, True
        msg.point_step, msg.row_step = 12, 12 * len(pts)
        msg.data = array.array('B', pts.tobytes())
        return msg

    def on_motion(self, frame):
        """librealsense callback thread: gyro and accel as one Imu message."""
        try:
            data = frame.as_motion_frame().get_motion_data()
            kind = frame.get_profile().stream_name()
        except Exception:                                      # noqa: BLE001
            return
        if kind == 'Accel':
            self.accel = (data.x, data.y, data.z)
            self.rates['accel'].tick()
            return
        if kind != 'Gyro' or self.accel is None:
            return
        self.rates['gyro'].tick()
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_imu_optical_frame'
        msg.orientation_covariance[0] = -1.0          # no orientation from this IMU
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = \
            float(data.x), float(data.y), float(data.z)
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = \
            (float(v) for v in self.accel)
        for i in (0, 4, 8):
            msg.angular_velocity_covariance[i] = 0.02 ** 2
            msg.linear_acceleration_covariance[i] = 0.2 ** 2
        self.pub_imu.publish(msg)

    # -- status -----------------------------------------------------------
    def publish_status(self):
        status = dict(self.state)
        status['rates_hz'] = {k: r.hz() for k, r in self.rates.items()}
        status['mount'] = {k: round(self.extrinsic[k], 4)
                           for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')}
        status['mount_calibrated'] = bool(self.extrinsic['calibrated'])
        self.pub_status.publish(String(data=json.dumps(status)))

    def destroy_node(self):
        self.running = False
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RealSenseNode()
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
