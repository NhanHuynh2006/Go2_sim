#!/usr/bin/env python3
"""Put the real Go2 into TF so RViz draws it where it is: the digital twin.

Inputs:

    /go2/odom                    odom -> base_link   the robot's own odometry (bridge), always there
    /go2/localization/map_odom   map  -> odom        go2_localization/map_localizer on our own map
    /go2/slam/odom               map  -> base_link   the Unitree app's localisation (bridge --slam)

Output is the REP-105 chain map -> odom -> base_link. odom -> base_link comes
straight from /go2/odom; map -> odom either arrives as such from map_localizer
or, from the app, is whatever makes the two agree, (map->base) * (odom->base)^-1.
Without either it holds its last value (identity at start), so the twin still
walks on odometry alone and snaps onto the map once something localises it.

The yaw of map -> odom is the heading correction localisation is applying on
top of odometry. It is logged, because a heading that "drifts while walking" is
exactly this number changing, and a start that is "wrong from the first step"
is this number being large from the first fix.

Everything is restamped with this machine's clock. The bridge stamps with the
robot's, which was measured 0.3 s ahead of the laptop over Wi-Fi, and TF
consumers reject transforms from the future.
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from tf2_ros import TransformBroadcaster


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def quat_rotate(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    # v' = q * v * q^-1, expanded.
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty,
            vy + w * ty + z * tx - x * tz,
            vz + w * tz + x * ty - y * tx)


def compose(a, b):
    """a * b for (translation, quaternion) pairs."""
    ta, qa = a
    tb, qb = b
    rt = quat_rotate(qa, tb)
    return ((ta[0] + rt[0], ta[1] + rt[1], ta[2] + rt[2]), quat_mul(qa, qb))


def inverse(a):
    t, (x, y, z, w) = a
    qi = (-x, -y, -z, w)
    rt = quat_rotate(qi, t)
    return ((-rt[0], -rt[1], -rt[2]), qi)


def pose_of(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


class TwinTf(Node):

    def __init__(self):
        super().__init__('twin_tf')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        odom_topic = self.declare_parameter('odom_topic', '/go2/odom').value
        slam_topic = self.declare_parameter('slam_odom_topic', '/go2/slam/odom').value
        # map -> odom straight from go2_localization/map_localizer, which knows
        # the odometry at the moment of its scans better than we do here.
        map_odom_topic = self.declare_parameter('map_odom_topic',
                                                '/go2/localization/map_odom').value
        self.trail_step = self.declare_parameter('trail_step', 0.05).value
        # Nav2 subscribes to odometry reliably; /go2/odom crosses Wi-Fi
        # best-effort and cannot match that. The copy made here, on this
        # machine, can. '' turns it off.
        odom_out = self.declare_parameter('odom_out', '/odom').value
        self.pub_odom = self.create_publisher(Odometry, odom_out, 10) if odom_out else None

        self.tf = TransformBroadcaster(self)
        self.odom_base = None
        self.map_odom = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        self.localised = False
        self.trail = Path()
        self.trail.header.frame_id = self.map_frame
        self.pub_trail = self.create_publisher(Path, '/go2/twin/trail', 1)

        # Best-effort, newest only: the bridge publishes the pose that way so a
        # lost Wi-Fi packet costs one sample instead of stalling the stream.
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, odom_topic, self.on_odom, latest)
        self.create_subscription(Odometry, slam_topic, self.on_slam, latest)
        self.create_subscription(Odometry, map_odom_topic, self.on_map_odom, latest)
        self.create_timer(0.05, self.publish_map_odom)
        self.create_timer(5.0, self.report)

    def on_odom(self, msg):
        self.odom_base = pose_of(msg)
        stamp = self.get_clock().now().to_msg()
        if self.pub_odom is not None:
            msg.header.stamp = stamp
            msg.header.frame_id = self.odom_frame
            msg.child_frame_id = self.base_frame
            self.pub_odom.publish(msg)
        # map -> odom goes out with the same stamp. RViz draws a frame at the
        # latest time the whole chain has in common, so a map -> odom that only
        # came from the 20 Hz timer held the body up to 50 ms in the past.
        self.send(self.map_frame, self.odom_frame, self.map_odom, stamp)
        self.send(self.odom_frame, self.base_frame, self.odom_base, stamp)
        self.extend_trail(stamp)

    def on_slam(self, msg):
        if self.odom_base is None:
            return
        if not self.localised:
            self.get_logger().info('app localisation received — twin now on the map')
        self.localised = True
        self.map_odom = compose(pose_of(msg), inverse(self.odom_base))

    def on_map_odom(self, msg):
        if not self.localised:
            self.get_logger().info('map localisation received — twin now on the map')
        self.localised = True
        self.map_odom = pose_of(msg)

    def publish_map_odom(self):
        self.send(self.map_frame, self.odom_frame, self.map_odom,
                  self.get_clock().now().to_msg())

    def send(self, parent, child, pose, stamp):
        (x, y, z), (qx, qy, qz, qw) = pose
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        t.transform.rotation.x, t.transform.rotation.y = qx, qy
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf.sendTransform(t)

    def extend_trail(self, stamp):
        (x, y, z), q = compose(self.map_odom, self.odom_base)
        if self.trail.poses:
            last = self.trail.poses[-1].pose.position
            if math.hypot(x - last.x, y - last.y) < self.trail_step:
                return
        ps = PoseStamped()
        ps.header.frame_id = self.map_frame
        ps.header.stamp = stamp
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
        ps.pose.orientation.x, ps.pose.orientation.y = q[0], q[1]
        ps.pose.orientation.z, ps.pose.orientation.w = q[2], q[3]
        self.trail.poses.append(ps)
        self.trail.header.stamp = stamp
        self.pub_trail.publish(self.trail)

    def report(self):
        if self.odom_base is None:
            # Discovery across Wi-Fi takes a few seconds; only the later
            # reports mean something is actually wrong.
            self.get_logger().warning(
                'no /go2/odom yet — is the bridge running, same ROS_DOMAIN_ID?')
            return
        (x, y, _), q = self.map_odom
        state = 'localised' if self.localised else 'odometry only (not localised on a map)'
        self.get_logger().info(
            f'{state}: map->odom x={x:+.2f} y={y:+.2f} yaw={math.degrees(yaw_of(q)):+.1f} deg')


def main():
    rclpy.init()
    node = TwinTf()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
