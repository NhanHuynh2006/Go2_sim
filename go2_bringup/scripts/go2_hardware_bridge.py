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
"""

import argparse
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from sensor_msgs.msg import Imu, JointState, PointCloud2, PointField
from nav_msgs.msg import Odometry

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_, SportModeState_

# Joint order as the Go2 reports it in LowState.motor_state.
JOINT_NAMES = [
    'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
    'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
    'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
    'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
]


class HardwareBridge(Node):

    def __init__(self, args):
        super().__init__('go2_hardware_bridge')
        sensor_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=5,
                                reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.min_radius = args.min_radius
        self.lidar_frame = args.lidar_frame
        self.base_frame = args.base_frame
        self.odom_frame = args.odom_frame

        # The cloud goes out RELIABLE even though it is sensor data. A sweep is
        # ~60 kB, which UDP fragments; over Wi-Fi, best-effort loses one fragment
        # and the whole sample with it, and the topic looks silent while
        # discovery insists a publisher exists. Reliable retransmits the missing
        # fragment. IMU and joint states stay best-effort - they are small and
        # arrive 300 times a second.
        cloud_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=2,
                               reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub_cloud = self.create_publisher(PointCloud2, args.cloud_topic, cloud_qos)
        self.pub_imu = self.create_publisher(Imu, args.imu_topic, sensor_qos)
        self.pub_joints = self.create_publisher(JointState, args.joint_topic, 10)
        self.pub_odom = self.create_publisher(Odometry, args.odom_topic, 10)

        self.counts = {'cloud': 0, 'state': 0, 'sport': 0, 'cloud_errors': 0}
        # The Go2 reports lowstate and sportmodestate at ~300 Hz. Forwarding
        # every one of them from Python starves the LiDAR callback of the GIL:
        # measured on the robot, the 15.6 Hz cloud arrived at 1.6 Hz until these
        # were decimated. 50 Hz is more than a twin needs.
        self.state_period = 1.0 / max(args.state_rate, 1e-3)
        self.last_state = 0.0
        self.last_sport = 0.0
        self.dropped_points = 0
        self.kept_points = 0

        ChannelSubscriber('rt/utlidar/cloud', PointCloud2_).Init(self.on_cloud, 10)
        ChannelSubscriber('rt/lowstate', LowState_).Init(self.on_lowstate, 10)
        try:
            ChannelSubscriber('rt/sportmodestate', SportModeState_).Init(self.on_sport, 10)
        except Exception as exc:                                   # noqa: BLE001
            self.get_logger().warn(f'no sportmodestate ({exc}); odometry will be silent')

        self.create_timer(5.0, self.report)
        self.get_logger().info(
            f'bridging utlidar/lowstate/sportmodestate -> {args.cloud_topic}, '
            f'{args.imu_topic}, {args.joint_topic}, {args.odom_topic}')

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
        out = PointCloud2()
        out.header.stamp = self.stamp()
        out.header.frame_id = self.lidar_frame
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
        far_enough = (xyz ** 2).sum(axis=1) > self.min_radius ** 2
        keep_mask = finite & far_enough
        keep = rows[keep_mask].tobytes()
        n = int(keep_mask.sum())
        self.kept_points += n
        self.dropped_points += (len(raw) // step) - n

        out.width = n
        out.row_step = step * n
        out.data = bytes(keep)
        self.pub_cloud.publish(out)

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
        self.pub_imu.publish(imu)

        js = JointState()
        js.header.stamp = imu.header.stamp
        js.name = JOINT_NAMES
        js.position = [float(m.q) for m in msg.motor_state[:12]]
        js.velocity = [float(m.dq) for m in msg.motor_state[:12]]
        js.effort = [float(m.tau_est) for m in msg.motor_state[:12]]
        self.pub_joints.publish(js)

    def on_sport(self, msg):
        self.counts['sport'] += 1
        now = time.monotonic()
        if now - self.last_sport < self.state_period:
            return
        self.last_sport = now
        od = Odometry()
        od.header.stamp = self.stamp()
        od.header.frame_id = self.odom_frame
        od.child_frame_id = self.base_frame
        p = msg.position
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = map(float, p)
        q = msg.imu_state.quaternion
        od.pose.pose.orientation.w, od.pose.pose.orientation.x = float(q[0]), float(q[1])
        od.pose.pose.orientation.y, od.pose.pose.orientation.z = float(q[2]), float(q[3])
        v = msg.velocity
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.linear.z = map(float, v)
        od.twist.twist.angular.z = float(msg.yaw_speed)
        self.pub_odom.publish(od)

    def report(self):
        total = self.kept_points + self.dropped_points
        pct = (100.0 * self.dropped_points / total) if total else 0.0
        self.get_logger().info(
            f"cloud {self.counts['cloud']} (errors {self.counts['cloud_errors']}), "
            f"lowstate {self.counts['state']}, "
            f"sportmode {self.counts['sport']} | points dropped as padding: {pct:.0f} %")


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
    ap.add_argument('--state-rate', type=float, default=50.0,
                    help='Hz for imu/joints/odom; the robot reports at ~300')
    ap.add_argument('--min-radius', type=float, default=0.05,
                    help='drop points this close to the sensor origin (padding)')
    args = ap.parse_args()

    ChannelFactoryInitialize(0, args.interface)
    rclpy.init()
    node = HardwareBridge(args)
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
