#!/usr/bin/env python3
"""Publish a real Go2's sensors as ROS 2 topics, from the robot's own Jetson.

Runs **on the robot** (Ubuntu 20.04 / ROS 2 Foxy / Python 3.8), not on the
workstation. It reads Unitree's private DDS on `eth0` through `unitree_sdk2py`
and republishes the canonical topics from `go2_bringup/config/interfaces.yaml`,
so code written against the simulation runs unchanged against hardware.

    # on the robot
    source /opt/ros/foxy/setup.bash
    source ~/cyclonedds_ws/install/local_setup.bash      # cyclone 0.10, see below
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI=file:///tmp/cyclonedds_both.xml
    python3 go2_hardware_bridge.py

    # on the workstation (Humble): the topics simply appear
    ros2 topic hz /go2/lidar/points

Measured on a Go2 EDU (2026-08): Foxy + CycloneDDS on the robot and Humble +
FastDDS on the laptop interoperate over Wi-Fi without a bridge process — plain
DDS discovery finds them. What does *not* work out of the box:

* Cyclone must be told about `wlan0`. The stock `~/cyclonedds_ws/cyclonedds.xml`
  lists `eth0` only, which is the private link to the robot's MCU, so nothing
  leaves the machine. The `<Interfaces>` element also needs Cyclone >= 0.8; the
  Foxy system package is older and rejects it, hence sourcing `cyclonedds_ws`.
* `rt/utlidar/cloud_deskewed` pads a fixed 10 000-point buffer with exact
  (0, 0, 0): on hardware, 10 000 of 10 436 points were padding. This bridge
  publishes the raw `rt/utlidar/cloud` instead, which carries a real per-point
  `time` field, and drops points at the origin anyway.

With `--slam` it also forwards what the Unitree Go app's own
LiDAR SLAM (`unitree_lidar_slam`, the `rt/uslam/*` topics, running on the main
board) publishes once a map is loaded — the pose, the map, the live scan in map
coordinates and the planned path — so a workstation can draw the robot on the
map it was taught in the app. Those topics are silent until the app loads a map.
"""

# array.array, not bytes: on Foxy, assigning bytes to a uint8[] message field
# validates every element in Python -- measured 182 ms for one 640x480 colour
# image, against 0.2 ms for array.array. It held the camera to 3 Hz.
import array
import argparse
import json
import threading
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy,
                       QoSDurabilityPolicy)

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu, JointState, PointCloud2, PointField
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import (HeightMap_, LowState_, SportModeState_,
                                                    WirelessController_)

# Joint order as the Go2 reports it in LowState.motor_state (FR, FL, RR, RL x
# hip, thigh, calf), named the way unitree_go2_description's URDF names them -
# CHAMP style, rf/lf/rh/lh x hip/upper_leg/lower_leg - which is also what the
# simulation publishes. Unitree's own names matched none of the URDF joints, so
# robot_state_publisher ignored them and the twin's legs never moved. Axes and
# limits in the URDF are Unitree's, so the angles need no conversion.
JOINT_NAMES = [
    'rf_hip_joint', 'rf_upper_leg_joint', 'rf_lower_leg_joint',
    'lf_hip_joint', 'lf_upper_leg_joint', 'lf_lower_leg_joint',
    'rh_hip_joint', 'rh_upper_leg_joint', 'rh_lower_leg_joint',
    'lh_hip_joint', 'lh_upper_leg_joint', 'lh_lower_leg_joint',
]


# Covariances for what the bridge publishes. All-zero covariance, which is what
# ROS messages default to, tells a Kalman filter the measurement is perfect: it
# follows every sample exactly, and its outlier gate can reject nothing -- the
# one thing robot_localization is here to do (a ten-metre odometry jump has been
# seen on this robot). Values are per message, for ~50 Hz input: centimetres of
# position, a hundredth of a radian of heading, and a large number for the axes
# a planar robot never estimates.
ODOM_POSE_COV = [0.01 ** 2, 0.0, 0.0, 0.0, 0.0, 0.0,
                 0.0, 0.01 ** 2, 0.0, 0.0, 0.0, 0.0,
                 0.0, 0.0, 1e3, 0.0, 0.0, 0.0,
                 0.0, 0.0, 0.0, 1e3, 0.0, 0.0,
                 0.0, 0.0, 0.0, 0.0, 1e3, 0.0,
                 0.0, 0.0, 0.0, 0.0, 0.0, 0.01 ** 2]
ODOM_TWIST_COV = [0.05 ** 2, 0.0, 0.0, 0.0, 0.0, 0.0,
                  0.0, 0.05 ** 2, 0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 1e3, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 1e3, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0, 1e3, 0.0,
                  0.0, 0.0, 0.0, 0.0, 0.0, 0.03 ** 2]
IMU_ORIENTATION_COV = [0.02 ** 2, 0.0, 0.0, 0.0, 0.02 ** 2, 0.0, 0.0, 0.0, 0.05 ** 2]
IMU_GYRO_COV = [0.01 ** 2, 0.0, 0.0, 0.0, 0.01 ** 2, 0.0, 0.0, 0.0, 0.01 ** 2]
IMU_ACCEL_COV = [0.2 ** 2, 0.0, 0.0, 0.0, 0.2 ** 2, 0.0, 0.0, 0.0, 0.2 ** 2]


class HardwareBridge(Node):

    def __init__(self, args):
        super().__init__('go2_hardware_bridge')
        sensor_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=5,
                                reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.min_radius = args.min_radius
        self.lidar_frame = args.lidar_frame
        self.base_frame = args.base_frame
        self.odom_frame = args.odom_frame
        self.odom_scale = float(args.odom_scale)

        # The cloud goes out RELIABLE even though it is sensor data. A sweep is
        # ~60 kB, which UDP fragments; over Wi-Fi, best-effort loses one fragment
        # and the whole sample with it, and the topic looks silent while
        # discovery insists a publisher exists. Reliable retransmits the missing
        # fragment.
        cloud_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=2,
                               reliability=QoSReliabilityPolicy.RELIABLE)
        # State keeps only the newest sample and, by default, goes out
        # best-effort: over Wi-Fi a reliable reader holds every later pose back
        # until a lost one is repaired (a heartbeat/NACK round trip), which
        # showed up as 0.4-1 s stalls in the twin. robot_state_publisher and
        # twin_tf subscribe best-effort; a node that insists on a reliable
        # subscription cannot match this writer - start with --state-qos reliable.
        state_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                               reliability=QoSReliabilityPolicy.RELIABLE
                               if args.state_qos == 'reliable'
                               else QoSReliabilityPolicy.BEST_EFFORT)
        self.pub_cloud = self.create_publisher(PointCloud2, args.cloud_topic, cloud_qos)
        self.pub_imu = self.create_publisher(Imu, args.imu_topic, sensor_qos)
        self.pub_joints = self.create_publisher(JointState, args.joint_topic, state_qos)
        self.pub_odom = self.create_publisher(Odometry, args.odom_topic, state_qos)

        self.counts = {'cloud': 0, 'state': 0, 'sport': 0, 'cloud_errors': 0,
                       'heightmap': 0, 'heightmap_sparse': 0}
        self.state_period = 1.0 / max(args.state_rate, 1e-3)
        self.cloud_period = 1.0 / args.lidar_rate if args.lidar_rate > 0 else None
        self.last_state = 0.0
        self.last_sport = 0.0
        self.last_cloud = 0.0
        self.dropped_points = 0
        self.kept_points = 0
        # Height of the base above the odom origin: ~0.32 m standing, ~0.07 m
        # lying. The motion path uses it to know whether StandUp is needed.
        # Standing or lying: SportModeState.body_height (0.32 up, 0.07 down).
        # NOT the odometry z, which is height above wherever odom started and
        # reads ~0 either way - the bridge believed a standing robot was down.
        self.odom_pose = None
        # Limits the safety gate uses; they apply whether or not driving is on,
        # because /go2/status reports the gate either way.
        self.max_tilt = np.radians(args.max_tilt)
        self.foot_load = args.foot_load
        self.remote_hold = args.remote_hold
        self.remote_deadband = args.remote_deadband
        self.min_battery = args.min_battery
        self.body_height = None
        self.feet = None
        self.rpy = None
        self.battery = None
        self.motor_temp = None
        self.telemetry = {}

        # What to subscribe to is the whole performance story (measured on the
        # robot, 2026-09-11). rt/lowstate arrives at 502 Hz and rt/sportmodestate
        # at 301 Hz; every sample is deserialised in Python before it can be
        # dropped, which pinned the bridge at 100 % of a core, backed up the SDK
        # queues and delivered the twin's pose ~380 ms late in 200-400 ms bursts.
        # The defaults take the same information from lighter topics:
        #   joints/IMU <- rt/lf/lowstate (20 Hz, Unitree's own decimated copy)
        #   odometry   <- rt/utlidar/robot_odom (151 Hz Odometry, the L1
        #                 lidar-inertial estimate - better than leg odometry)
        # and the LiDAR, whose deserialisation alone is expensive in Python, is
        # only subscribed to when asked for.
        #
        # queueLen 0 on purpose: with a queue, the SDK's BQueue.Put drops the
        # *new* sample when full and keeps the old ones, so under load the
        # handler works through stale data. With 0 the handler runs straight in
        # the DDS listener, and every handler here returns early when decimated.
        #
        # The subscribers are kept in self.channels. Unreferenced, a queueLen-0
        # subscriber is held alive only by a reference cycle through its own
        # listener, and the garbage collector tears the reader down at a random
        # moment: lf/lowstate delivered two samples and went silent. (With a
        # queue, the SDK's reader thread happened to keep it alive.)
        self.channels = []
        low_topic = 'rt/lowstate' if args.joints == 'full' else 'rt/lf/lowstate'
        self.subscribe(low_topic, LowState_, self.on_lowstate)
        if args.odom_source == 'sport':
            self.subscribe('rt/sportmodestate', SportModeState_, self.on_sport)
        else:
            self.subscribe('rt/utlidar/robot_odom', Odometry_, self.on_robot_odom)
        if self.cloud_period:
            self.subscribe('rt/utlidar/cloud', PointCloud2_, self.on_cloud)

        # Unitree's own terrain map, 128 x 128 cells of 6 cm (7.7 m around the
        # robot) in the odom frame, built from the same L1. Far denser than the
        # ~20 returns a single sweep leaves in a thin scan band, which is what
        # left Nav2's local costmap empty and its speed regulated to zero.
        self.pub_terrain = self.create_publisher(PointCloud2, args.terrain_topic, sensor_qos)
        self.terrain_period = 1.0 / args.terrain_rate if args.terrain_rate > 0 else None
        self.last_terrain = 0.0
        self.terrain_height = args.terrain_height
        self.terrain_self = args.terrain_self
        if self.terrain_period:
            self.subscribe('rt/utlidar/height_map_array', HeightMap_, self.on_height_map)
        # The remote: when a human touches a stick, the bridge stops driving.
        self.remote_active = 0.0
        self.subscribe('rt/wirelesscontroller', WirelessController_, self.on_remote)

        # Posture and health, whether or not this bridge may drive: body height
        # says standing or lying, foot_force says the robot is actually on its
        # feet, and both gate the command path.
        if args.odom_source != 'sport':
            self.subscribe('rt/lf/sportmodestate', SportModeState_, self.on_sport_state)
        self.pub_status = self.create_publisher(String, '/go2/status', 5)
        self.create_timer(0.5, self.publish_status)

        if args.slam:
            self.setup_slam(args)
        self.sport = None
        if args.allow_motion:
            self.setup_motion(args)

        self.create_timer(5.0, self.report)
        self.get_logger().info(
            f'bridging {low_topic} -> {args.joint_topic}, {args.imu_topic}; '
            f'{"rt/sportmodestate" if args.odom_source == "sport" else "rt/utlidar/robot_odom"}'
            f' -> {args.odom_topic}'
            + (f'; rt/utlidar/cloud -> {args.cloud_topic} at {args.lidar_rate:g} Hz'
               if self.cloud_period else '; lidar off')
            + (f'; uslam -> {args.slam_ns}/*' if args.slam else ''))

    def subscribe(self, topic, typ, cb, queue_len=0):
        ch = ChannelSubscriber(topic, typ)
        ch.Init(cb, queue_len)
        self.channels.append(ch)

    def setup_slam(self, args):
        ns = args.slam_ns
        self.map_frame = args.map_frame
        self.scan_period = 1.0 / max(args.slam_scan_rate, 1e-3)
        self.last_scan = 0.0
        # The map and the path change rarely and a late subscriber - RViz opened
        # after the app loaded the map - must still get them: latch both.
        latched = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        cloud_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=2,
                               reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub_slam_odom = self.create_publisher(Odometry, f'{ns}/odom', 10)
        self.pub_slam_map = self.create_publisher(PointCloud2, f'{ns}/map', latched)
        self.pub_slam_scan = self.create_publisher(PointCloud2, f'{ns}/scan', cloud_qos)
        self.pub_slam_path = self.create_publisher(Path, f'{ns}/global_path', latched)
        self.pub_slam_log = self.create_publisher(String, f'{ns}/log', 50)
        for key in ('slam_odom', 'slam_map', 'slam_scan', 'slam_path', 'slam_log'):
            self.counts[key] = 0

        subs = [
            ('rt/uslam/localization/odom', Odometry_, self.on_slam_odom),
            ('rt/uslam/cloud_map', PointCloud2_, self.on_slam_map),
            ('rt/uslam/localization/cloud_world', PointCloud2_, self.on_slam_scan),
            ('rt/uslam/navigation/global_path', PointCloud2_, self.on_slam_path),
            ('rt/uslam/server_log', String_, self.slam_logger('server_log')),
            ('rt/uslam/client_command', String_, self.slam_logger('client_command')),
        ]
        for topic, typ, cb in subs:
            self.subscribe(topic, typ, self.guarded(topic, cb))

    def guarded(self, topic, cb):
        # Same reason as on_cloud: the SDK swallows callback exceptions.
        def f(msg):
            try:
                cb(msg)
            except Exception as exc:                               # noqa: BLE001
                self.get_logger().error(f'{topic} callback failed: {exc!r}',
                                        throttle_duration_sec=10.0)
        return f

    def on_slam_odom(self, msg):
        self.counts['slam_odom'] += 1
        od = Odometry()
        od.header.stamp = self.stamp()
        # Pose of the body in the app's map. Frames are renamed to the canonical
        # ones; the originals go to the log once so a mismatch is visible.
        od.header.frame_id = self.map_frame
        od.child_frame_id = self.base_frame
        if self.counts['slam_odom'] == 1:
            self.get_logger().info(f'uslam odom frames: {msg.header.frame_id!r} -> '
                                   f'{msg.child_frame_id!r}')
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.odom_pose = ((p.x, p.y, p.z),
                          np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = p.x, p.y, p.z
        od.pose.pose.orientation.x, od.pose.pose.orientation.y = q.x, q.y
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = q.z, q.w
        t = msg.twist.twist
        od.twist.twist.linear.x, od.twist.twist.linear.y = t.linear.x, t.linear.y
        od.twist.twist.angular.z = t.angular.z
        self.pub_slam_odom.publish(od)

    def on_slam_map(self, msg):
        self.counts['slam_map'] += 1
        out, total = self.filtered_cloud(msg, self.map_frame, 0.0)
        self.get_logger().info(f'uslam map: {out.width} points ({total - out.width} padding)')
        self.pub_slam_map.publish(out)

    def on_slam_scan(self, msg):
        self.counts['slam_scan'] += 1
        now = time.monotonic()
        if now - self.last_scan < self.scan_period:
            return
        self.last_scan = now
        out, _ = self.filtered_cloud(msg, self.map_frame, 0.0)
        self.pub_slam_scan.publish(out)

    def on_slam_path(self, msg):
        self.counts['slam_path'] += 1
        out, _ = self.filtered_cloud(msg, self.map_frame, 0.0)
        rows = np.frombuffer(bytes(out.data), dtype=np.uint8).reshape(-1, out.point_step)
        offs = {f.name: f.offset for f in out.fields}
        xyz = np.stack([rows[:, offs[a]:offs[a] + 4].copy().view(np.float32).ravel()
                        for a in ('x', 'y', 'z')], axis=1)
        path = Path()
        path.header = out.header
        for x, y, z in xyz.tolist():
            ps = PoseStamped()
            ps.header = out.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.pub_slam_path.publish(path)

    def slam_logger(self, name):
        def f(msg):
            self.counts['slam_log'] += 1
            self.pub_slam_log.publish(String(data=f'{name}: {msg.data}'))
        return f

    def stamp(self):
        return self.get_clock().now().to_msg()

    def on_cloud(self, msg):
        # Exceptions raised inside a DDS callback are swallowed by the SDK, so
        # the topic just goes quiet with no hint why. Catch and log instead.
        try:
            self._on_cloud(msg)
        except Exception as exc:                                   # noqa: BLE001
            if self.counts['cloud_errors'] < 3:
                self.get_logger().error(f'cloud callback failed: {exc!r}')
            self.counts['cloud_errors'] += 1

    def _on_cloud(self, msg):
        self.counts['cloud'] += 1
        now = time.monotonic()
        if now - self.last_cloud < self.cloud_period:
            return
        self.last_cloud = now
        out, total = self.filtered_cloud(msg, self.lidar_frame, self.min_radius)
        self.kept_points += out.width
        self.dropped_points += total - out.width
        self.pub_cloud.publish(out)

    def filtered_cloud(self, msg, frame, min_radius):
        """Copy a Unitree cloud into a ROS one, without NaNs or origin padding.

        min_radius=0 still drops points at exactly (0, 0, 0): that is padding in
        a map cloud too, while genuine points near the map origin survive.
        """
        out = PointCloud2()
        out.header.stamp = self.stamp()
        out.header.frame_id = frame
        out.height = 1
        out.is_bigendian = False
        out.is_dense = True
        out.point_step = msg.point_step
        out.fields = [PointField(name=f.name, offset=f.offset,
                                 datatype=f.datatype, count=f.count)
                      for f in msg.fields]

        # Drop the origin padding before it reaches anything that builds a map.
        # Vectorised on purpose: a per-point Python loop over ~4 000 points at
        # 15 Hz, sharing the GIL with a 300 Hz lowstate callback, published
        # nothing at all - the topic simply stayed silent.
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        step = msg.point_step
        rows = raw[:(len(raw) // step) * step].reshape(-1, step)
        offs = {f.name: f.offset for f in msg.fields}
        xyz = np.stack([rows[:, offs[a]:offs[a] + 4].copy().view(np.float32).ravel()
                        for a in ('x', 'y', 'z')], axis=1)
        finite = np.isfinite(xyz).all(axis=1)
        far_enough = (xyz ** 2).sum(axis=1) > min_radius ** 2
        keep_mask = finite & far_enough
        n = int(keep_mask.sum())

        out.width = n
        out.row_step = step * n
        out.data = array.array('B', rows[keep_mask].tobytes())
        return out, len(rows)

    def on_lowstate(self, msg):
        self.counts['state'] += 1
        now = time.monotonic()
        if now - self.last_state < self.state_period:
            return
        self.last_state = now
        imu = Imu()
        imu.header.stamp = self.stamp()
        imu.header.frame_id = 'imu_link'
        q = msg.imu_state.quaternion          # Unitree order: w, x, y, z
        imu.orientation.w, imu.orientation.x = float(q[0]), float(q[1])
        imu.orientation.y, imu.orientation.z = float(q[2]), float(q[3])
        g = msg.imu_state.gyroscope
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = map(float, g)
        a = msg.imu_state.accelerometer
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = map(float, a)
        imu.orientation_covariance = IMU_ORIENTATION_COV
        imu.angular_velocity_covariance = IMU_GYRO_COV
        imu.linear_acceleration_covariance = IMU_ACCEL_COV
        self.pub_imu.publish(imu)

        js = JointState()
        js.header.stamp = imu.header.stamp
        js.name = JOINT_NAMES
        js.position = [float(m.q) for m in msg.motor_state[:12]]
        js.velocity = [float(m.dq) for m in msg.motor_state[:12]]
        js.effort = [float(m.tau_est) for m in msg.motor_state[:12]]
        self.pub_joints.publish(js)

        # What the robot knows about its own footing. LowState.foot_force reads
        # 38-45 per foot standing (SportModeState.foot_force is all zeros on
        # this robot, so it is useless); rpy tells a fall from a stand.
        self.feet = [int(f) for f in msg.foot_force]
        self.rpy = [float(v) for v in msg.imu_state.rpy]
        self.battery = (int(msg.bms_state.soc), float(msg.power_v))
        self.motor_temp = max(int(m.temperature) for m in msg.motor_state[:12])
        # Extra telemetry for the operator's dashboard. getattr: field sets
        # differ a little between Go2 firmware releases, and a missing one
        # must not take the bridge down.
        self.telemetry.update(
            power_a=round(float(getattr(msg, 'power_a', 0.0)), 2),
            bms_current_ma=int(getattr(msg.bms_state, 'current', 0)),
            motor_temps=[int(m.temperature) for m in msg.motor_state[:12]],
            yaw_deg=round(float(np.degrees(msg.imu_state.rpy[2])), 1))

    def on_sport(self, msg):
        self.counts['sport'] += 1
        self.on_sport_state(msg)
        now = time.monotonic()
        if now - self.last_sport < self.state_period:
            return
        self.last_sport = now
        od = Odometry()
        od.header.stamp = self.stamp()
        od.header.frame_id = self.odom_frame
        od.child_frame_id = self.base_frame
        p = msg.position
        q_ = msg.imu_state.quaternion
        self.odom_pose = ((float(p[0]), float(p[1]), float(p[2])),
                          np.arctan2(2 * (q_[0] * q_[3] + q_[1] * q_[2]),
                                     1 - 2 * (q_[2] * q_[2] + q_[3] * q_[3])))
        k = self.odom_scale
        od.pose.pose.position.x, od.pose.pose.position.y = k * float(p[0]), k * float(p[1])
        od.pose.pose.position.z = float(p[2])
        q = msg.imu_state.quaternion
        od.pose.pose.orientation.w, od.pose.pose.orientation.x = float(q[0]), float(q[1])
        od.pose.pose.orientation.y, od.pose.pose.orientation.z = float(q[2]), float(q[3])
        v = msg.velocity
        od.twist.twist.linear.x, od.twist.twist.linear.y = k * float(v[0]), k * float(v[1])
        od.twist.twist.linear.z = float(v[2])
        od.twist.twist.angular.z = float(msg.yaw_speed)
        od.pose.covariance, od.twist.covariance = ODOM_POSE_COV, ODOM_TWIST_COV
        self.pub_odom.publish(od)

    def on_robot_odom(self, msg):
        # rt/utlidar/robot_odom: already odom -> base_link, as a nav_msgs
        # Odometry. Copied field for field, restamped like everything else.
        self.counts['sport'] += 1
        now = time.monotonic()
        if now - self.last_sport < self.state_period:
            return
        self.last_sport = now
        od = Odometry()
        od.header.stamp = self.stamp()
        od.header.frame_id = self.odom_frame
        od.child_frame_id = self.base_frame
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        k = self.odom_scale
        # Unscaled on purpose: odom_pose places Unitree's height map, which is
        # in Unitree's own odom frame. Scaled, the robot's own footprint was
        # looked for 0.19 x its distance from the odom origin away from where
        # it is, and its body came out as an obstacle 0.4-0.6 m in front.
        self.odom_pose = ((p.x, p.y, p.z),
                          np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = \
            k * p.x, k * p.y, p.z
        od.pose.pose.orientation.x, od.pose.pose.orientation.y = q.x, q.y
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = q.z, q.w
        t = msg.twist.twist
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.linear.z = \
            k * t.linear.x, k * t.linear.y, t.linear.z
        od.twist.twist.angular.x, od.twist.twist.angular.y, od.twist.twist.angular.z = \
            t.angular.x, t.angular.y, t.angular.z
        od.pose.covariance, od.twist.covariance = ODOM_POSE_COV, ODOM_TWIST_COV
        self.pub_odom.publish(od)

    # -- commands ---------------------------------------------------------

    def setup_motion(self, args):
        """geometry_msgs/Twist on args.cmd_topic -> SportClient.Move, guarded.

        Off unless --allow-motion. Every command is clamped to the --max-*
        limits, re-sent at 20 Hz while fresh (the sport service expects a steady
        stream), and the robot is told StopMove once the last command is older
        than --cmd-timeout: Wi-Fi dropping, Nav2 crashing or the laptop lid
        closing must stop the dog, not leave it walking at the last speed.
        The remote control keeps working throughout; L2+B still damps.
        """
        from geometry_msgs.msg import Twist
        from unitree_sdk2py.go2.sport.sport_client import SportClient

        self.sport = SportClient()
        # 0.3 s, not 3: every SportClient call except Move blocks until the
        # robot answers, and this one runs inside a timer callback - a 3 s wait
        # stalls the whole bridge. The reply is usually ~1 ms, and its code says
        # nothing anyway (measured: StopMove answers -1 while lying down and the
        # robot still obeys Move once it is balancing).
        self.sport.SetTimeout(0.3)
        self.sport.Init()
        self.limits = (args.max_vx, args.max_vy, args.max_wz)
        self.cmd_timeout = args.cmd_timeout
        self.stand_delay = args.stand_delay
        self.swallow_window = args.swallow_window
        self.stop_after = args.stop_after
        self.rebalance_after = args.rebalance_after
        self.ready_at = 0.0
        self.last_drive = 0.0
        self.last_gate_log = 0.0
        self.sport_mode = None
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_time = 0.0
        self.moving = False
        self.counts['cmd'] = 0
        self.create_subscription(Twist, args.cmd_topic, self.on_cmd, 10)
        # 50 Hz: what the robot's own scripts send. At 20 Hz a 3 s turn came out
        # noticeably weaker.
        self.create_timer(0.02, self.drive)
        self.get_logger().warning(
            f'MOTION ENABLED: {args.cmd_topic} drives the robot, |vx|<={args.max_vx} '
            f'|vy|<={args.max_vy} m/s |wz|<={args.max_wz} rad/s, stops after '
            f'{args.cmd_timeout} s without a command')

    def on_cmd(self, msg):
        vx, vy, wz = self.limits
        clamp = lambda v, lim: max(-lim, min(lim, float(v)))  # noqa: E731
        self.cmd = (clamp(msg.linear.x, vx), clamp(msg.linear.y, vy), clamp(msg.angular.z, wz))
        self.cmd_time = time.monotonic()
        self.counts['cmd'] += 1

    def drive(self):
        age = time.monotonic() - self.cmd_time
        if self.moving and self.cmd_timeout <= age < self.stop_after:
            # A short gap in the stream - Nav2 replanning, a dropped Wi-Fi
            # packet - is held with a zero Move, not StopMove. StopMove starts
            # the firmware's "ignore Move for ~1 s" window, and with Nav2's
            # 1 Hz replans that window swallowed most of every command burst:
            # the robot twitched instead of walking.
            self.sport.Move(0.0, 0.0, 0.0)
            return
        fresh = age < self.cmd_timeout
        if fresh:
            if not self.moving:
                self.moving = True
                threading.Thread(target=self.wake, daemon=True).start()
            gate = self.unsafe()
            if gate is not None and 'lying' not in gate:
                if time.monotonic() - self.last_gate_log > 2.0:
                    self.last_gate_log = time.monotonic()
                    self.get_logger().warning(f'not driving: {gate}')
                return
            if time.monotonic() >= self.ready_at:
                self.sport.Move(*self.cmd)
            self.last_drive = time.monotonic()
        elif self.moving:
            self.stop_motion('no command for %.1f s' % self.cmd_timeout)

    def on_sport_state(self, msg):
        self.body_height = float(msg.body_height)
        self.sport_mode = int(msg.mode)
        try:
            self.telemetry.update(
                mode=int(msg.mode), gait=int(getattr(msg, 'gait_type', -1)),
                velocity=[round(float(v), 2) for v in list(msg.velocity)[:2]],
                yaw_speed=round(float(getattr(msg, 'yaw_speed', 0.0)), 2),
                range_obstacle=[round(float(v), 2)
                                for v in list(getattr(msg, 'range_obstacle', []))[:4]])
        except (TypeError, ValueError):
            pass

    def on_height_map(self, msg):
        """Unitree's terrain grid -> a cloud of the cells that stand proud of the
        ground, in base_link so the costmap ray-traces clearing from the robot."""
        # Counted before any early return, so the periodic log tells "Unitree is
        # not sending a height map" (it went silent with the robot lying down)
        # apart from "it is sending one with too little in it".
        self.counts['heightmap'] += 1
        now = time.monotonic()
        if now - self.last_terrain < self.terrain_period or self.odom_pose is None:
            return
        self.last_terrain = now
        try:
            grid = np.asarray(msg.data, dtype=np.float32)
            if grid.size != msg.width * msg.height:
                return
            grid = grid.reshape(msg.height, msg.width)
            known = np.isfinite(grid) & (np.abs(grid) < 1e3)        # 1e9 means "not seen"
            if known.sum() < 50:
                self.counts['heightmap_sparse'] += 1
                return
            iy, ix = np.nonzero(known)
            x = msg.origin[0] + ix * msg.resolution
            y = msg.origin[1] + iy * msg.resolution
            z = grid[known]
            (ox, oy, _), yaw = self.odom_pose
            near = (np.abs(x - ox) < 1.0) & (np.abs(y - oy) < 1.0)
            ground = float(np.median(z[near])) if near.sum() > 20 else float(np.median(z))
            # The robot is not an obstacle to itself: Unitree's height map carries
            # its body and legs, and they came out as a ring of lethal cells
            # around the footprint that pinned Nav2's speed regulation at zero.
            tall = (z > ground + self.terrain_height) & (
                np.hypot(x - ox, y - oy) > self.terrain_self)
            if not tall.any():
                self.publish_cloud_xyz(np.empty((0, 3), np.float32))
                return
            # into base_link: the costmap clears along rays from the cloud frame
            c, s_ = np.cos(-yaw), np.sin(-yaw)
            dx, dy = x[tall] - ox, y[tall] - oy
            pts = np.stack([dx * c - dy * s_, dx * s_ + dy * c,
                            np.zeros(int(tall.sum()), np.float32)], axis=1)
            self.publish_cloud_xyz(pts.astype(np.float32))
        except Exception as exc:                                   # noqa: BLE001
            self.get_logger().warning(f'height map failed: {exc!r}', once=True)

    def publish_cloud_xyz(self, pts):
        msg = PointCloud2()
        msg.header.stamp = self.stamp()
        msg.header.frame_id = self.base_frame
        msg.height, msg.width = 1, len(pts)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate(('x', 'y', 'z'))]
        msg.is_bigendian, msg.is_dense = False, True
        msg.point_step, msg.row_step = 12, 12 * len(pts)
        msg.data = array.array('B', pts.tobytes())
        self.pub_terrain.publish(msg)

    def on_remote(self, msg):
        # 0.15, not 0.05: the sticks rest a little off centre and the bridge
        # kept refusing to drive, reporting a remote that nobody was touching.
        d = self.remote_deadband
        if (abs(msg.lx) > d or abs(msg.ly) > d or abs(msg.rx) > d or
                abs(msg.ry) > d or msg.keys):
            self.remote_active = time.monotonic()

    def unsafe(self):
        """Why the robot must not be driven right now, or None."""
        if time.monotonic() - self.remote_active < self.remote_hold:
            return 'the remote is being used - hands off'
        if self.battery is not None and self.battery[0] < self.min_battery:
            return 'battery %d %%' % self.battery[0]
        if self.body_height is not None and self.body_height < 0.20:
            return 'lying down (body %.2f m)' % self.body_height
        if self.rpy is not None and max(abs(self.rpy[0]), abs(self.rpy[1])) > self.max_tilt:
            return 'tilted %.0f/%.0f deg - fallen?' % (np.degrees(self.rpy[0]), np.degrees(self.rpy[1]))
        if self.feet is not None and sum(f > self.foot_load for f in self.feet) < 3:
            return 'only %d feet loaded %s' % (sum(f > self.foot_load for f in self.feet), self.feet)
        return None

    def publish_status(self):
        if self.feet is None:
            return
        gate = self.unsafe()
        status = {
            'body_height': round(self.body_height, 3) if self.body_height is not None else None,
            'feet': self.feet,
            'roll_deg': round(np.degrees(self.rpy[0]), 1),
            'pitch_deg': round(np.degrees(self.rpy[1]), 1),
            'battery_pct': self.battery[0],
            'battery_v': round(self.battery[1], 1),
            'motor_temp_max': self.motor_temp,
            'driving': bool(getattr(self, 'moving', False)),
            'blocked': gate,
            'foot_contact': [f > self.foot_load for f in self.feet],
        }
        status.update(self.telemetry)
        self.pub_status.publish(String(data=json.dumps(status)))

    def wake(self):
        """Get the robot standing and balancing, off the executor thread.

        Two things were measured on the robot and both are in here:

        * Move does nothing while the robot lies down, and nothing while it
          stands in the remote's stand-lock, so it needs StandUp/BalanceStand
          first - but those block for seconds, and doing that inside the timer
          callback stalled the bridge long enough for a 2.5 s command burst to
          expire before a single Move went out.
        * the firmware swallows Move for about a second after any other sport
          command. The robot's own choreography scripts carry the same note
          ("lenh lui bi firmware nuot sach") and work around it with a pause.

        So: wake in a thread, and hold Move back until the window has passed.
        Standing already and driven recently, there is nothing to do at all.
        """
        lying = self.body_height is not None and self.body_height < 0.20
        idle = time.monotonic() - self.last_drive > self.rebalance_after
        if not lying and not idle:
            return
        self.ready_at = time.monotonic() + 60.0          # hold Move until ready
        if lying:
            self.get_logger().info('robot is down - StandUp, BalanceStand, then driving')
            self.sport.StandUp()
            time.sleep(self.stand_delay)
        else:
            self.get_logger().info('BalanceStand, then driving')
        self.sport.BalanceStand()
        time.sleep(self.swallow_window)
        self.ready_at = time.monotonic()

    def stop_motion(self, why):
        if getattr(self, 'sport', None) is None:
            return
        self.moving = False
        code = self.sport.StopMove()
        self.get_logger().info(f'StopMove ({why}), code {code}')

    def report(self):
        total = self.kept_points + self.dropped_points
        pct = (100.0 * self.dropped_points / total) if total else 0.0
        slam = ''
        if 'slam_odom' in self.counts:
            c = self.counts
            slam = (f" | uslam odom {c['slam_odom']}, map {c['slam_map']}, "
                    f"scan {c['slam_scan']}, path {c['slam_path']}, log {c['slam_log']}")
        cmd = f", commands {self.counts['cmd']}" if 'cmd' in self.counts else ''
        self.get_logger().info(
            f"cloud {self.counts['cloud']} (errors {self.counts['cloud_errors']}), "
            f"lowstate {self.counts['state']}, "
            f"sportmode {self.counts['sport']}{cmd}, heightmap {self.counts['heightmap']} "
            f"({self.counts['heightmap_sparse']} too sparse) "
            f"| points dropped as padding: {pct:.0f} %"
            + slam)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--interface', default='eth0', help="the Go2's own DDS link")
    ap.add_argument('--cloud-topic', default='/go2/lidar/points')
    ap.add_argument('--imu-topic', default='/go2/imu/data')
    ap.add_argument('--joint-topic', default='/go2/joint_states')
    ap.add_argument('--odom-topic', default='/go2/odom')
    ap.add_argument('--lidar-frame', default='utlidar')
    ap.add_argument('--base-frame', default='base_link')
    ap.add_argument('--odom-frame', default='odom')
    ap.add_argument('--state-rate', type=float, default=60.0,
                    help='max Hz for imu/joints/odom (odometry arrives at 151 Hz)')
    # Measured 2026-09-15 on a 150 m corridor walk with the Ouster OS1: every
    # 2 s of walking, point-to-plane ICP between OS1 frames moved 1.19-1.21x
    # what rt/utlidar/robot_odom reported, at every speed from 0.3 to 1 m/s,
    # and the LiDAR-corrected map is 60 m long where the odometry-only one is
    # 50. A loop closing on odometry does not reveal this: a scale error
    # closes a loop perfectly. 1.0 reproduces the raw odometry.
    ap.add_argument('--odom-scale', type=float, default=1.19,
                    help='multiply odometry x/y and linear velocity by this')
    ap.add_argument('--odom-source', choices=['lidar', 'sport'], default='lidar',
                    help='lidar: rt/utlidar/robot_odom (151 Hz, light); '
                         'sport: rt/sportmodestate (301 Hz, leg odometry, heavy)')
    ap.add_argument('--joints', choices=['lf', 'full'], default='lf',
                    help='lf: rt/lf/lowstate at 20 Hz; full: rt/lowstate at 502 Hz (heavy)')
    ap.add_argument('--state-qos', choices=['best_effort', 'reliable'], default='best_effort',
                    help='QoS of odom/joints; reliable stalls on Wi-Fi loss')
    ap.add_argument('--lidar-rate', type=float, default=0.0,
                    help='Hz to forward rt/utlidar/cloud; 0 = do not subscribe at all. '
                         'It competes with the pose for ~1.5-2 MB/s of Wi-Fi')
    ap.add_argument('--min-radius', type=float, default=0.05,
                    help='drop points this close to the sensor origin (padding)')
    ap.add_argument('--slam', action='store_true',
                    help="also forward the Unitree app's own SLAM (rt/uslam/*)")
    ap.add_argument('--slam-ns', default='/go2/slam')
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--slam-scan-rate', type=float, default=2.0,
                    help='Hz for the live scan in map coordinates (it is large)')
    ap.add_argument('--allow-motion', action='store_true',
                    help='subscribe to --cmd-topic and drive the robot with it')
    ap.add_argument('--cmd-topic', default='/go2/cmd_vel')
    ap.add_argument('--max-vx', type=float, default=0.5, help='m/s, forward/back')
    ap.add_argument('--max-vy', type=float, default=0.3, help='m/s, sideways')
    ap.add_argument('--max-wz', type=float, default=0.8, help='rad/s, turning')
    ap.add_argument('--cmd-timeout', type=float, default=0.5,
                    help='seconds without a command before StopMove')
    ap.add_argument('--stand-delay', type=float, default=3.0,
                    help='seconds to let StandUp finish before balancing')
    ap.add_argument('--stop-after', type=float, default=2.0,
                    help='seconds of silence before StopMove; shorter gaps are held at zero speed')
    ap.add_argument('--swallow-window', type=float, default=1.0,
                    help='seconds after BalanceStand during which the firmware ignores Move')
    ap.add_argument('--terrain-topic', default='/go2/terrain/obstacles')
    ap.add_argument('--terrain-rate', type=float, default=4.0,
                    help="Hz for Unitree's height map as an obstacle cloud; 0 = off")
    ap.add_argument('--terrain-height', type=float, default=0.12,
                    help='m above the local ground before terrain counts as an obstacle')
    ap.add_argument('--terrain-self', type=float, default=0.55,
                    help='m around the robot excluded from the terrain cloud: its own body')
    ap.add_argument('--remote-deadband', type=float, default=0.15,
                    help='stick movement beyond this counts as a human taking over')
    ap.add_argument('--remote-hold', type=float, default=2.0,
                    help='seconds after a remote stick moves during which the bridge will not drive')
    ap.add_argument('--min-battery', type=int, default=15,
                    help='refuse to drive below this battery percentage')
    ap.add_argument('--max-tilt', type=float, default=25.0,
                    help='deg of roll or pitch beyond which the robot is not driven')
    ap.add_argument('--foot-load', type=int, default=10,
                    help='LowState.foot_force above which a foot counts as loaded '
                         '(38-45 per foot standing)')
    ap.add_argument('--rebalance-after', type=float, default=20.0,
                    help='seconds of not driving after which BalanceStand is sent again')
    args = ap.parse_args()

    ChannelFactoryInitialize(0, args.interface)
    rclpy.init()
    node = HardwareBridge(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_motion('bridge shutting down')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
