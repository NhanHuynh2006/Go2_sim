#!/usr/bin/env python3
"""Drive a list of GPS waypoints with Nav2.

    ros2 run go2_navigation gps_waypoint_follower -- --waypoints waypoints.yaml
    ros2 run go2_navigation gps_waypoint_follower -- --lat 10.8508 --lon 106.7720

Latitude/longitude are converted to the map frame with navsat_transform_node's
/fromLL service — the same node that anchors the map frame in Phase 1, so the
conversion is consistent with the localization by construction. Then
FollowWaypoints does the driving.

waypoints.yaml:

    waypoints:
      - {latitude: 10.85065, longitude: 106.77185, yaw_deg: 0.0}
      - {latitude: 10.85072, longitude: 106.77192}
"""

import argparse
import math
import sys

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node

try:
    from nav2_msgs.action import FollowWaypoints
except ImportError:                                  # pragma: no cover
    FollowWaypoints = None
from robot_localization.srv import FromLL


class GpsWaypointFollower(Node):

    def __init__(self):
        super().__init__('gps_waypoint_follower')
        self.from_ll = self.create_client(FromLL, '/fromLL')
        self.nav = (ActionClient(self, FollowWaypoints, 'follow_waypoints')
                    if FollowWaypoints else None)

    def to_map(self, lat, lon, alt=0.0, timeout=10.0):
        if not self.from_ll.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(
                '/fromLL is not available — start the Phase 1 localization first: '
                'ros2 launch go2_localization gps_localization.launch.py')
        req = FromLL.Request()
        req.ll_point.latitude = float(lat)
        req.ll_point.longitude = float(lon)
        req.ll_point.altitude = float(alt)
        future = self.from_ll.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if future.result() is None:
            raise RuntimeError('/fromLL call timed out')
        return future.result().map_point

    def follow(self, poses, timeout=600.0):
        if self.nav is None:
            raise RuntimeError(
                'nav2_msgs is not installed — install Nav2 first: '
                'sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup')
        if not self.nav.wait_for_server(timeout_sec=20.0):
            raise RuntimeError('the follow_waypoints action server is not up')
        goal = FollowWaypoints.Goal()
        goal.poses = poses
        # Nav2 sends feedback at 20 Hz; log only when the waypoint actually
        # changes, otherwise the console fills with the same line 20 times a
        # second and hides everything else.
        self._last_wp = -1

        def on_feedback(fb):
            wp = fb.feedback.current_waypoint
            if wp != self._last_wp:
                self._last_wp = wp
                self.get_logger().info(f'heading for waypoint {wp + 1}/{len(poses)}')

        send = self.nav.send_goal_async(goal, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            raise RuntimeError('Nav2 rejected the waypoint goal')
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=timeout)
        res = result.result()
        missed = list(res.result.missed_waypoints) if res else None
        self.get_logger().info(f'finished, missed waypoints: {missed}')
        return missed


def build_pose(node, point, yaw_deg=0.0):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position = point
    yaw = math.radians(yaw_deg)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--waypoints', help='YAML file with a list of lat/lon')
    ap.add_argument('--lat', type=float)
    ap.add_argument('--lon', type=float)
    ap.add_argument('--yaw-deg', type=float, default=0.0)
    ap.add_argument('--dry-run', action='store_true',
                    help='only convert to map coordinates and print them')
    args = ap.parse_args(argv if argv is not None else sys.argv[1:])

    if args.waypoints:
        with open(args.waypoints) as f:
            items = yaml.safe_load(f)['waypoints']
    elif args.lat is not None and args.lon is not None:
        items = [{'latitude': args.lat, 'longitude': args.lon, 'yaw_deg': args.yaw_deg}]
    else:
        ap.error('give --waypoints FILE or --lat/--lon')

    rclpy.init()
    node = GpsWaypointFollower()
    try:
        poses = []
        for wp in items:
            point = node.to_map(wp['latitude'], wp['longitude'], wp.get('altitude', 0.0))
            node.get_logger().info(
                f'({wp["latitude"]:.6f}, {wp["longitude"]:.6f}) -> '
                f'map ({point.x:.2f}, {point.y:.2f})')
            poses.append(build_pose(node, point, wp.get('yaw_deg', 0.0)))
        if not args.dry_run:
            node.follow(poses)
    except (RuntimeError, KeyboardInterrupt) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
