#!/usr/bin/env python3
"""Drive the Go2 along a planned route across its own map, avoiding what it meets.

Three tiers, and each one is there because the literature and this robot agree
it should be:

1. **Tracking: regulated pure pursuit.** The route is a planned path down
   mostly empty corridors, so following it well matters far more than
   re-deciding where to go sixty times a second. RPP scales speed by the
   curvature of the arc it is about to drive and by how close anything is,
   which gives a continuous velocity profile rather than the
   accelerate-brake-accelerate of a sampling planner whose winner keeps
   changing. Macenski et al., "Regulated Pure Pursuit for Robot Path Tracking"
   (Autonomous Robots, 2023); a quadruped mine-navigation system reached 100 %
   success over 717 m at 0.38-0.48 m/s, CPU only, on this controller.
2. **Avoidance: MPPI.** When the arc RPP wants is obstructed, an MPPI
   controller plans a two-second trajectory that goes round. It weights
   hundreds of sampled control sequences by exp(-cost/lambda) and takes their
   mean, so consecutive plans agree and the body does not jerk between discrete
   choices. Williams et al., IEEE T-RO 34(6), 2018; recommended over DWB for
   this case by Macenski et al., Robotics and Autonomous Systems 168, 2023.
3. **Re-planning: A\\* over the map.** If MPPI cannot find a way through
   either, the obstacle is inflated into the map lattice and a detour is
   planned with A\\* from here to a point further up the tour
   (route_grid.Lattice.astar), then followed until it rejoins. Dijkstra stays
   where it belongs -- planning the tour itself, which is a many-goal query
   that needs the distance to every unvisited point at once and which A\\*
   cannot answer.

What this replaced, and why it was wrong: a single heading picked each tick out
of a fan of candidates. That is a reflex, not a plan -- it cannot see that a
clear-looking heading runs into a wall a metre later, and it has no notion of
rejoining the route, so it wandered. SCAN-Planner (2026) reports the same
failure mode for heading-based avoidance on quadrupeds: inefficient paths and
local minima.

Two clocks, on purpose. The map pose (map_localizer's map->odom composed with
/go2/odom) says *where along the route* the robot is; it only has to be right
to a few centimetres and it lands about once a second. Control runs on
/go2/odom alone, which is smooth and never jumps, and everything the planners
see is in the odom frame, so a map correction slides the reference instead of
banging the rudder over.

Run it on the robot, not the operator's laptop: one L1 sweep is 128 kB, and
shipping it over Wi-Fi starves /go2/odom until the bridge's 0.5 s timeout stops
the robot, which looks exactly like a stuttering gait. See docs/RUN.md 6.4.

RViz: /go2/tour/path (the tour), /go2/tour/detour (the way round something),
/go2/tour/plan (the trajectory being executed), /go2/tour/trail,
/go2/tour/carrot.
"""

import json
import math
import os
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker

from go2_localization.map_localizer import cloud_xyz
from go2_localization.scan_match import R_BASE_LIDAR, T_BASE_LIDAR, outside_body
from go2_navigation.local_planner import MPPI, LocalWindow, RegulatedPurePursuit, clear_goal
from go2_navigation.route_grid import ClearanceMap, Lattice, resample


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def roll_pitch(q):
    sinr = 2 * (q.w * q.x + q.y * q.z)
    cosr = 1 - 2 * (q.x * q.x + q.y * q.y)
    sinp = max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))
    return math.atan2(sinr, cosr), math.asin(sinp)


def level(pts, roll, pitch):
    """Rotate a base_link cloud into a gravity-aligned frame.

    The body pitches several degrees every stride and base_link pitches with
    it, so the floor ahead swings up and down in z: at 1.5 m, six degrees lifts
    it 0.16 m, straight into any height band meant to catch obstacles, and the
    robot brakes for the ground it is standing on.
    """
    # world <- body is Ry(pitch) Rx(roll); the negated angles this used to
    # apply are nearly the inverse and doubled the error instead of removing
    # it. Checked on the robot: the IMU quaternion's pitch agrees in sign with
    # gravity as its accelerometer measures it, so the standard convention
    # holds (go2_perception/test/test_camera_geometry.py has the arithmetic).
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return pts @ (ry @ rx).T


class TourDriver(Node):

    def __init__(self):
        super().__init__('tour_driver')
        p = self.declare_parameter

        p('route', os.path.expanduser('~/go2_maps/lab_route.txt'))
        p('map', os.path.expanduser('~/go2_maps/lab'))
        p('cmd_topic', '/go2/cmd_vel')
        p('cloud_topic', '/go2/lidar/points')
        p('terrain_topic', '/go2/terrain/obstacles')
        # The RealSense's depth, already reduced on the robot to the obstacle
        # band in base_link (go2_perception/realsense_node). It covers the
        # 0.3-3 m right in front of the chest, where the head-mounted L1 looks
        # over the top of low things and its own legs hide the rest.
        p('camera_topic', '/go2/camera/obstacles')
        # The Ouster OS1's obstacle band (go2_perception/ouster_node): 32 beams,
        # 360 degrees, already levelled and in base_link.
        p('ouster_topic', '/go2/ouster/obstacles')
        # Steps, kerbs, drops and holes (go2_navigation/terrain_map): the ground
        # itself, which the height bands above look straight over.
        p('terrain_elev_topic', '/go2/terrain/untraversable')
        # People, from YOLO on the colour image lifted to 3D with the aligned
        # depth (go2_perception/detection_range). A person is given a ring of
        # virtual obstacle round them, so the planners keep a walking distance
        # instead of the body radius they would give a bin.
        p('detections_topic', '/go2/detections_3d')
        p('people_classes', ['person'])
        # 0.35 (was 0.55): with the body radius on top a person closed a 2.5 m
        # corridor completely, and the robot dithered in front of them instead
        # of passing. 0.35 + 0.41 still leaves ~0.5 m between shoulder and body.
        p('people_clearance', 0.35)     # m of extra ring round a person
        p('people_memory', 2.0)         # s a person is remembered after leaving view
        p('odom_topic', '/go2/odom')
        p('imu_topic', '/go2/imu/data')
        p('map_odom_topic', '/go2/localization/map_odom')

        # 0.55, not 0.45: swept over 24 obstacle scenarios (tools/tune_mppi.py),
        # 0.55 finishes 13 % sooner than 0.45 with the same success rate and the
        # same clearance. Above it the success rate falls and the time stops
        # improving. The bridge must be started with --max-vx 0.6 to let it
        # through; its own default cap is 0.5.
        p('max_speed', 0.55)            # m/s
        p('min_speed', 0.12)            # m/s RPP will not go below while running
        p('max_turn', 0.7)              # rad/s
        p('accel', 0.8)                 # m/s2
        p('ang_accel', 3.0)             # rad/s2
        p('plan_rate', 10.0)            # Hz; MPPI's dt is 1/this
        p('command_rate', 50.0)         # Hz the bridge is fed at
        p('samples', 320)               # MPPI rollouts per cycle
        p('horizon', 2.0)               # s the MPPI trajectory looks ahead
        p('robot_radius', 0.34)         # m, body half-diagonal plus a margin

        p('z_low', -0.15)               # m in the levelled frame
        p('z_high', 0.50)
        p('memory', 1.5)                # s of sweeps kept as the obstacle picture
        p('stale_after', 1.0)           # s without perception before crawling
        p('map_clearance', 0.33)        # m the static map must offer to be drivable

        p('blocked_timeout', 2.0)       # s MPPI may fail before a detour is planned
        p('detour_span', 6.0)           # m up the route a detour aims for
        p('detour_retry', 6.0)          # s between detour attempts
        # A detour may be longer than the stretch it replaces -- that is the
        # point -- but not many times longer. Without this, A* answered a 6 m
        # obstruction with a 116 m lap of the building, which is a different
        # journey, not a way round.
        p('detour_limit', 4.0)          # multiple of the direct distance allowed
        p('give_up_after', 25.0)        # s blocked before skipping up the route
        p('skip_ahead', 1.5)            # m to skip when nothing works
        p('abandon_off_route', 5.0)     # m off route that ends the run
        # (1 - match score)^2, published by map_localizer as the pose variance.
        # 0.16 is a score of 0.6, where its own matcher calls a match weak.
        # Driving on a pose that bad walked the robot 14 m off the line while
        # it believed it was following it.
        p('max_pose_var', 0.16)
        p('pose_grace', 3.0)            # s of bad pose before holding still
        p('start_index', -1)            # -1: the nearest route point
        p('reverse_if_behind', True)    # walk the route backwards if facing that way

        g = self.get_parameter
        self.odom_topic = str(g('odom_topic').value)
        val = lambda k: g(k).value                              # noqa: E731
        self.vmax = float(val('max_speed'))
        self.dt = 1.0 / float(val('plan_rate'))
        self.radius = float(val('robot_radius'))
        self.z_low, self.z_high = float(val('z_low')), float(val('z_high'))
        self.memory = float(val('memory'))
        self.stale_after = float(val('stale_after'))
        self.map_need = float(val('map_clearance'))
        self.blocked_timeout = float(val('blocked_timeout'))
        self.detour_span = float(val('detour_span'))
        self.detour_retry = float(val('detour_retry'))
        self.detour_limit = float(val('detour_limit'))
        self.give_up_after = float(val('give_up_after'))
        self.skip_ahead = float(val('skip_ahead'))
        self.abandon_off = float(val('abandon_off_route'))
        self.max_pose_var = float(val('max_pose_var'))
        self.pose_grace = float(val('pose_grace'))
        self.reverse_if_behind = bool(val('reverse_if_behind'))
        self.people_classes = set(str(c) for c in val('people_classes'))
        self.people_clearance = float(val('people_clearance'))
        self.people_memory = float(val('people_memory'))

        self.route = np.loadtxt(str(val('route')))
        # Median, not the first segment: smoothing leaves a few near-coincident
        # points, and one of those as the yardstick turned a 3 m skip into 11 m.
        self.spacing = max(1e-3, float(np.median(
            np.hypot(*np.diff(self.route, axis=0).T))))
        self.map = ClearanceMap(str(val('map')))
        self.lattice = Lattice(self.map)

        self.window = LocalWindow(half_size=4.0, res=0.10)
        self.rpp = RegulatedPurePursuit(
            max_speed=self.vmax, min_speed=float(val('min_speed')),
            max_turn=float(val('max_turn')), radius=self.radius)
        self.mppi = MPPI(horizon=float(val('horizon')), dt=self.dt,
                         samples=int(val('samples')), max_speed=self.vmax,
                         max_turn=float(val('max_turn')), accel=float(val('accel')),
                         ang_accel=float(val('ang_accel')), radius=self.radius)
        self._offsets = None            # lazily built window sampling grid

        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.odom = None
        self.map_odom = None
        self.attitude = (0.0, 0.0)
        self.pose_var = 0.0
        self.sweeps = []

        self.create_subscription(Odometry, str(val('odom_topic')), self.on_odom,
                                 best_effort)
        self.create_subscription(Odometry, str(val('map_odom_topic')),
                                 self.on_map_odom, 10)
        self.create_subscription(Imu, str(val('imu_topic')), self.on_imu, best_effort)
        self.create_subscription(PointCloud2, str(val('cloud_topic')), self.on_cloud,
                                 best_effort)
        self.create_subscription(PointCloud2, str(val('terrain_topic')),
                                 self.on_terrain, best_effort)
        self.create_subscription(PointCloud2, str(val('camera_topic')),
                                 self.on_camera, best_effort)
        self.create_subscription(PointCloud2, str(val('ouster_topic')),
                                 lambda m: self.on_band(m, 'ouster'), best_effort)
        self.create_subscription(PointCloud2, str(val('terrain_elev_topic')),
                                 lambda m: self.on_band(m, 'ground'), best_effort)
        try:
            from vision_msgs.msg import Detection3DArray
            self.create_subscription(Detection3DArray, str(val('detections_topic')),
                                     self.on_detections, 10)
        except ImportError:
            self.get_logger().warning('vision_msgs missing: people will be treated as '
                                      'ordinary obstacles')
        self.people = []                # (stamp, odom x, odom y, label, score)
        self.status_pub = self.create_publisher(String, '/go2/tour/status', 1)
        self.last_status = 0.0

        self.cmd_pub = self.create_publisher(Twist, str(val('cmd_topic')), 10)
        self.path_pub = self.create_publisher(Path, '/go2/tour/path', latched)
        self.detour_pub = self.create_publisher(Path, '/go2/tour/detour', 1)
        self.plan_pub = self.create_publisher(Path, '/go2/tour/plan', 1)
        self.trail_pub = self.create_publisher(Path, '/go2/tour/trail', 1)
        self.carrot_pub = self.create_publisher(Marker, '/go2/tour/carrot', 1)
        # PointStamped as well: Marker changed shape after Foxy and the laptop's
        # RViz cannot decode one sent from the robot.
        self.carrot_point_pub = self.create_publisher(PointStamped, '/go2/tour/carrot_point', 1)

        self.index = int(val('start_index'))
        self.command = (0.0, 0.0)
        self.detour = None              # (N, 2) map-frame polyline, or None
        self.detour_index = 0
        self.last_detour_try = -1e9
        self.trail = []
        self.travelled = 0.0
        self.last_odom = None
        self.blocked_since = None
        self.pose_bad_since = None
        self.map_odom_time = 0.0
        self.mode = 'tracking'
        self.mode_since = 0.0
        self.clear_cycles = 0
        self.pose_good_since = None
        self.holding = False
        self.arc_block = None
        self.started = None
        self.last_marker = self.last_log = 0.0
        self.cycles = self.mppi_cycles = self.stuck_cycles = 0
        self.finished = False

        self.path_pub.publish(self.as_path(self.route[::2]))
        self.create_timer(self.dt, self.plan)
        self.create_timer(1.0 / float(val('command_rate')), self.send)
        self.get_logger().info(
            'route %s: %d points, %.1f m | RPP tracking, MPPI %d x %.1f s for '
            'avoidance, A* for detours' % (val('route'), len(self.route),
                                           np.hypot(*np.diff(self.route, axis=0).T).sum(),
                                           int(val('samples')), float(val('horizon'))))

    # -- inputs ---------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        q = msg.pose.pose
        self.odom = (q.position.x, q.position.y, yaw_of(q.orientation))

    def on_map_odom(self, msg):
        q = msg.pose.pose
        self.map_odom = (q.position.x, q.position.y, yaw_of(q.orientation))
        self.pose_var = float(msg.pose.covariance[0])
        self.map_odom_time = self.now()

    def on_imu(self, msg):
        self.attitude = roll_pitch(msg.orientation)

    def on_cloud(self, msg):
        if self.odom is None:
            return
        raw = cloud_xyz(msg)
        if raw.size == 0:
            return
        raw = raw[np.isfinite(raw).all(1)]
        pts = raw @ R_BASE_LIDAR.T + T_BASE_LIDAR
        pts = pts[outside_body(pts)]
        pts = level(pts, *self.attitude)
        pts = pts[(pts[:, 2] > self.z_low) & (pts[:, 2] < self.z_high)]
        if len(pts):
            self.remember(pts[:, :2], 'lidar')

    def on_terrain(self, msg):
        """Unitree's height map: already base_link, already thresholded.

        Eighteen times smaller than a raw sweep and computed on the robot, with
        the robot's own footprint cut out, so it needs no levelling or body
        filter of ours.
        """
        if self.odom is None:
            return
        pts = cloud_xyz(msg)
        if pts.size == 0:
            return
        pts = pts[np.isfinite(pts).all(1)]
        if len(pts):
            self.remember(pts[:, :2], 'terrain')

    def on_camera(self, msg):
        """RealSense depth obstacles: levelled and banded on the robot already."""
        if self.odom is None:
            return
        pts = cloud_xyz(msg)
        if pts.size == 0:
            return
        pts = pts[np.isfinite(pts).all(1)]
        if len(pts):
            self.remember(pts[:, :2], 'camera')

    def on_band(self, msg, source):
        """Any obstacle band already levelled and in base_link."""
        if self.odom is None:
            return
        pts = cloud_xyz(msg)
        if pts.size == 0:
            return
        pts = pts[np.isfinite(pts).all(1)]
        if len(pts):
            self.remember(pts[:, :2], source)

    def on_detections(self, msg):
        if self.odom is None:
            return
        from go2_perception.camera_geometry import get_hypothesis
        now = self.now()
        x, y, th = self.odom
        c, s = math.cos(th), math.sin(th)
        ring = np.linspace(0.0, 2.0 * math.pi, 16, endpoint=False)
        current = []
        for det in msg.detections:
            if not det.results:
                continue
            label, score = get_hypothesis(det.results[0])
            if label not in self.people_classes:
                continue
            # detection_range publishes in base_link.
            bx = det.bbox.center.position.x
            by = det.bbox.center.position.y
            ox, oy = x + c * bx - s * by, y + s * bx + c * by
            current.append((now, ox, oy, label, score))
            circle = np.column_stack([bx + self.people_clearance * np.cos(ring),
                                      by + self.people_clearance * np.sin(ring)])
            self.remember(np.vstack([[bx, by], circle]), 'person', ttl=self.people_memory)
        # The latest frame is who is there now; the rings in the obstacle memory
        # are what keeps a person who just stepped out of view avoided.
        if current:
            self.people = current
        else:
            self.people = [q for q in self.people if now - q[0] < self.people_memory]

    def remember(self, xy, source='lidar', ttl=None):
        """Stash body-frame points in the odom frame, where they stay put."""
        x, y, th = self.odom
        c, s = math.cos(th), math.sin(th)
        # A person stays in memory longer than a sweep does: they were seen at
        # five hertz and will not have vanished between two detections.
        stamp = self.now() + ((ttl - self.memory) if ttl else 0.0)
        self.sweeps.append((stamp,
                            np.column_stack([x + c * xy[:, 0] - s * xy[:, 1],
                                             y + s * xy[:, 0] + c * xy[:, 1]]),
                            source))

    # -- frames ---------------------------------------------------------------
    def map_pose(self):
        x, y, th = self.odom
        mx, my, mth = self.map_odom
        c, s = math.cos(mth), math.sin(mth)
        return mx + c * x - s * y, my + s * x + c * y, wrap(th + mth)

    def to_odom(self, xy):
        ox, oy, oth = self.map_odom
        c, s = math.cos(-oth), math.sin(-oth)
        d = np.atleast_2d(np.asarray(xy, float)) - np.array([ox, oy])
        return np.column_stack([c * d[:, 0] - s * d[:, 1],
                                s * d[:, 0] + c * d[:, 1]])

    def to_map(self, xy):
        ox, oy, oth = self.map_odom
        c, s = math.cos(oth), math.sin(oth)
        d = np.atleast_2d(np.asarray(xy, float))
        return np.column_stack([ox + c * d[:, 0] - s * d[:, 1],
                                oy + s * d[:, 0] + c * d[:, 1]])

    # -- perception -----------------------------------------------------------
    def obstacles(self):
        cutoff = self.now() - self.memory
        # Sweeps from different sources arrive out of order (a person is stamped
        # into the future to outlive a sweep), so filter rather than pop.
        self.sweeps = [q for q in self.sweeps if q[0] >= cutoff]
        if not self.sweeps:
            return np.empty((0, 2))
        return np.vstack([q[1] for q in self.sweeps])

    def nearest_by_source(self):
        """Distance from the robot to the closest point each sensor reports."""
        if self.odom is None:
            return {}
        x, y, _ = self.odom
        out = {}
        for _, pts, source in self.sweeps:
            if len(pts) == 0:
                continue
            d = float(np.hypot(pts[:, 0] - x, pts[:, 1] - y).min())
            out[source] = round(min(d, out.get(source, 99.0)), 2)
        return out

    def what_blocks(self, arc, live, blocked):
        """Which obstacle stopped the tracker: the closest point to its arc,
        from the sensors or from the static map, with where it is relative to
        the robot. Telemetry only."""
        if len(arc) == 0:
            return None
        best = None
        x, y, th = self.odom
        c, s = math.cos(th), math.sin(th)
        for name, pts in (('sensors', live), ('map', blocked)):
            if len(pts):
                pts = pts[np.hypot(pts[:, 0] - x, pts[:, 1] - y) < 2.5]
            if len(pts) == 0:
                continue
            d = np.hypot(pts[:, None, 0] - arc[None, :, 0], pts[:, None, 1] - arc[None, :, 1])
            k = int(np.argmin(d.min(1)))
            dist = float(d[k].min())
            if best is None or dist < best['arc_clearance_m']:
                dx, dy = pts[k, 0] - x, pts[k, 1] - y
                best = {'by': name, 'arc_clearance_m': round(dist, 2),
                        'fwd_m': round(c * dx + s * dy, 2), 'left_m': round(-s * dx + c * dy, 2),
                        'arc_len_m': round(float(np.hypot(*np.diff(arc, axis=0).T).sum()), 2)}
        return best

    def stale(self):
        real = [q[0] for q in self.sweeps if q[2] != 'person']
        return self.now() - max(real) if real else 1e3

    def forbidden_cells(self, centre):
        """Window cells the static map does not call drivable, as odom points.

        This is what stops the robot leaving the surveyed floor. On the open
        side of this building the LiDAR sees nothing at all, and nothing at all
        looks exactly like free space to a local planner.
        """
        n, res, half = self.window.n, self.window.res, self.window.half
        if self._offsets is None:
            axis = (np.arange(n) + 0.5) * res - half
            self._offsets = np.meshgrid(axis, axis)             # (cols, rows)
        gx = self._offsets[0] + centre[0]
        gy = self._offsets[1] + centre[1]
        ox, oy, oth = self.map_odom
        c, s = math.cos(oth), math.sin(oth)
        mx = ox + c * gx - s * gy
        my = oy + s * gx + c * gy
        rows = np.rint(self.map.H - 1 - (my - self.map.oy) / self.map.res).astype(int)
        cols = np.rint((mx - self.map.ox) / self.map.res).astype(int)
        inside = (rows >= 0) & (rows < self.map.H) & (cols >= 0) & (cols < self.map.W)
        clear = np.zeros((n, n))
        clear[inside] = self.map.clear[rows[inside], cols[inside]]
        # Standing closer to a wall than the map margin (put down there by
        # hand, or pushed), every cell round the robot is forbidden and no
        # trajectory is ever clear: on 2026-09-15 it stood 0.5 m from a wall
        # and planned nothing for a minute. Shrink the margin to what the robot
        # has now, so it may move along or away but never closer.
        here = self.map.at(*self.map_pose()[:2])
        need = min(self.map_need, max(0.0, here - self.radius - self.window.raster_margin - 0.02))
        bad = np.nonzero(clear < need)
        if len(bad[0]) == 0:
            return np.empty((0, 2))
        return np.column_stack([centre[0] - half + (bad[1] + 0.5) * res,
                                centre[1] - half + (bad[0] + 0.5) * res])

    # -- reference ------------------------------------------------------------
    def reference(self):
        if self.detour is not None:
            return self.detour, self.detour_index
        return self.route, self.index

    def advance(self, mx, my):
        """Project onto the route, forwards only, so the index cannot stick."""
        window = self.route[self.index:self.index + 120]
        self.index += int(np.hypot(window[:, 0] - mx, window[:, 1] - my).argmin())
        if self.detour is not None:
            d = self.detour[self.detour_index:self.detour_index + 40]
            self.detour_index += int(np.hypot(d[:, 0] - mx, d[:, 1] - my).argmin())
            if self.detour_index >= len(self.detour) - 2:
                self.get_logger().info('back on the route at point %d' % self.index)
                self.detour = None
                self.detour_pub.publish(self.as_path([]))
        return float(np.hypot(self.route[self.index, 0] - mx,
                              self.route[self.index, 1] - my))

    def plan_detour(self, mx, my, live_odom):
        """A* round the obstruction, from here to a point further up the tour."""
        self.last_detour_try = self.now()
        ahead = min(len(self.route) - 1,
                    self.index + int(self.detour_span / self.spacing))
        goal = self.route[ahead]

        extra = np.empty((0, 2))
        if len(live_odom):
            world = self.to_map(live_odom)
            # Only what the map does not already know about: the walls are in
            # the lattice already, and inflating them again closes the corridor.
            keep = np.array([self.map.at(x, y) >= self.map_need for x, y in world])
            extra = world[keep]

        self.lattice.block(extra, self.radius + 0.10)
        try:
            path = self.lattice.path((mx, my), (goal[0], goal[1]))
        finally:
            self.lattice.restore()
        if path is None or len(path) < 2:
            self.get_logger().warning('A* found no way round to point %d' % ahead)
            return False
        length = float(np.hypot(*np.diff(path, axis=0).T).sum())
        direct = float(np.hypot(goal[0] - mx, goal[1] - my))
        if length > self.detour_limit * max(direct, 1.0):
            self.get_logger().warning(
                'refusing a %.0f m detour round a %.1f m obstruction: that is a '
                'different journey, not a way past' % (length, direct))
            return False
        self.detour = resample(path, self.spacing)
        self.detour_index = 0
        self.get_logger().info('detour: %.1f m round a %.1f m obstruction, '
                               'rejoining at point %d' % (length, direct, ahead))
        self.detour_pub.publish(self.as_path(self.detour))
        return True

    # -- the loop -------------------------------------------------------------
    def plan(self):
        t0 = time.monotonic()
        try:
            self._plan()
        finally:
            # how long a cycle really takes, and how often one really runs: a
            # 10 Hz timer on a busy single-threaded executor is a wish
            now = time.monotonic()
            self.plan_ms = 0.9 * getattr(self, 'plan_ms', 0.0) + 0.1 * 1000.0 * (now - t0)
            gap = now - getattr(self, 'plan_last', now)
            self.plan_last = now
            if gap > 0:
                self.plan_hz = 0.9 * getattr(self, 'plan_hz', 10.0) + 0.1 / gap

    def _plan(self):
        if self.finished or self.odom is None or self.map_odom is None:
            return
        if self.hold_for_bad_pose():
            return

        ox, oy, oth = self.odom
        if self.last_odom is None:
            self.last_odom = (ox, oy)
        self.travelled += math.hypot(ox - self.last_odom[0], oy - self.last_odom[1])
        self.last_odom = (ox, oy)
        mx, my, mth = self.map_pose()

        if self.started is None:
            self.started = self.now()
            if self.index < 0:
                d = np.hypot(self.route[:, 0] - mx, self.route[:, 1] - my)
                near = int(d.argmin())
                # The route is a loop with a direction, the one it was planned
                # in. A robot put down facing the other way turned round to
                # follow it; walk it backwards instead - it covers the same
                # ground. Decided at the nearest point, BEFORE choosing where to
                # start: choosing first and then mirroring the index turned
                # "start of the loop" into "last point" and the tour ended
                # "complete" after 0 m (2026-09-16).
                if self.reverse_if_behind:
                    k = min(near + 5, len(self.route) - 1)
                    j = max(near - 5, 0)
                    dx, dy = self.route[k] - self.route[j]
                    ahead = math.atan2(dy, dx)
                    if abs(wrap(ahead - mth)) > math.radians(100):
                        self.route = self.route[::-1].copy()
                        d = d[::-1]
                        self.path_pub.publish(self.as_path(self.route[::2]))
                        self.get_logger().info('facing against the route: walking it '
                                               'in reverse')
                # A loop passes the start twice: at its beginning and at its
                # end. Take the earliest pass within a metre of the nearest,
                # or a robot put down at the start tours the last 20 m and
                # stops "complete".
                self.index = int(np.nonzero(d <= d.min() + 1.0)[0][0])
            self.get_logger().info('starting at point %d/%d, %.2f m off the route'
                                   % (self.index, len(self.route),
                                      np.hypot(self.route[self.index, 0] - mx,
                                               self.route[self.index, 1] - my)))

        off = self.advance(mx, my)
        if self.index >= len(self.route) - 2:
            return self.stop('tour complete')
        if off > self.abandon_off and self.detour is None:
            return self.stop('lost the route (%.1f m off)' % off)

        path, index = self.reference()
        # A slice of the reference around us, in odom. Ten points of it are
        # behind, so the tracker can still see the line it is rejoining.
        start = max(0, index - 10)
        path_odom = self.to_odom(path[start:index + 90])
        here = index - start

        live = self.obstacles()
        blocked = self.forbidden_cells((ox, oy))
        seen = (np.vstack([live, blocked]) if len(live) and len(blocked)
                else (live if len(live) else blocked))
        self.window.build((ox, oy), seen, path_odom)

        remaining = (len(path) - 1 - index) * self.spacing
        pose = (ox, oy, oth)
        self.cycles += 1

        # Tier 1: track the path.
        v, w, local_target, arc = self.rpp.command(
            pose, self.command[0], path_odom, here, self.window, remaining)
        target = start + local_target
        clear = self.rpp.arc_is_clear(arc, self.window)
        self.clear_cycles = self.clear_cycles + 1 if clear else 0
        # Hysteresis between tracking and avoiding. Deciding afresh every 0.1 s
        # flapped between the two at 5-10 Hz beside a person or a wall, each
        # tier commanding something different; once avoiding, keep avoiding
        # for a second and until the tracker's arc has been clear for 0.5 s.
        if self.mode != 'tracking' and clear:
            if self.now() - self.mode_since < 1.0 or self.clear_cycles < 5:
                clear = False
        if clear:
            if self.mode != 'tracking':
                self.mode, self.mode_since = 'tracking', self.now()
            self.blocked_since = None
            self.arc_block = None
            self.set_command(v, w)
            self.publish_plan(arc)
            self.publish_marks(mx, my, path, target, off, 'tracking')
            return

        # Tier 2: something is in the way of that arc; plan round it.
        if self.mode == 'tracking':
            self.mode, self.mode_since = 'avoiding', self.now()
        self.mppi_cycles += 1
        self.arc_block = self.what_blocks(arc, live, blocked)
        # Aim MPPI at the point the tracker wanted: going round the obstacle is
        # only useful if it ends up where the path was going anyway.
        goal = clear_goal(path_odom, here, self.window, room=self.radius + 0.3)
        command, plan, _ = self.mppi.step(pose, self.command[0], self.command[1],
                                          self.window, goal)
        if command is not None:
            self.blocked_since = None
            v, w = command
            # never back up while avoiding: a step back and a step forward is
            # the stutter, and the obstacle band behind the robot is the
            # least-seen part of its surroundings anyway
            self.set_command(max(0.0, v), w)
            if plan is not None:
                self.publish_plan(plan)
            self.publish_marks(mx, my, path, target, off, 'avoiding')
            return

        # Tier 3: no trajectory at all. Stop, then re-plan the route round it.
        self.stuck_cycles += 1
        self.set_command(0.0, 0.0)
        self.handle_blocked(mx, my, live)
        self.publish_marks(mx, my, path, target, off, 'blocked')

    def set_command(self, v, w):
        if self.stale() > self.stale_after:      # perception quiet: crawl, not freeze
            v = min(v, 0.15)
        # Acceleration limits and a steady 50 Hz stream are cmd_smoother's job,
        # in its own process, between this node and the bridge: done here, a
        # long planning cycle still left the bridge without commands.
        self.command = (float(v), float(w))

    def handle_blocked(self, mx, my, live):
        if self.blocked_since is None:
            self.blocked_since = self.now()
            return
        waited = self.now() - self.blocked_since
        if waited < self.blocked_timeout:
            return
        if self.now() - self.last_detour_try > self.detour_retry:
            if self.plan_detour(mx, my, live):
                self.blocked_since = None
                self.mppi.reset()
                return
        if waited > self.give_up_after:
            skip = min(len(self.route) - 1,
                       self.index + int(self.skip_ahead / self.spacing))
            self.get_logger().warning('blocked %.0f s, skipping %.1f m up the route'
                                      % (waited, self.skip_ahead))
            self.index = skip
            self.detour = None
            self.blocked_since = None
            self.mppi.reset()

    def hold_for_bad_pose(self):
        # A localiser that has gone quiet is as untrustworthy as one reporting a
        # bad match: it publishes at 2 Hz, so 3 s of silence means it is stuck
        # searching or dead.
        if self.now() - self.map_odom_time > 3.0:
            self.pose_var = 1.0
        if self.pose_var <= self.max_pose_var:
            self.pose_bad_since = None
            # Hysteresis: once holding, resume only after the pose has stayed
            # good for a second. A match score hovering round the threshold
            # otherwise toggled walk/stop/walk every update - a stutter.
            if self.holding:
                if self.pose_good_since is None:
                    self.pose_good_since = self.now()
                if self.now() - self.pose_good_since < 1.0:
                    self.command = (0.0, 0.0)
                    return True
            self.holding = False
            return False
        self.pose_good_since = None
        if self.pose_bad_since is None:
            self.pose_bad_since = self.now()
        if self.now() - self.pose_bad_since <= self.pose_grace:
            return False
        self.command = (0.0, 0.0)
        self.holding = True
        if self.now() - self.last_log > 5.0:
            self.last_log = self.now()
            self.get_logger().warning(
                'holding still: the map pose is not trustworthy (variance %.2f, '
                'match score about %.2f)'
                % (self.pose_var, 1.0 - math.sqrt(self.pose_var)))
        return True

    def send(self):
        """Feed the bridge steadily whatever the planner is doing.

        The bridge stops the robot after 0.5 s without a command, so a planning
        cycle that runs long must not become a gap in the command stream.
        """
        if self.finished:
            return
        msg = Twist()
        msg.linear.x, msg.angular.z = self.command
        self.cmd_pub.publish(msg)

    # -- output ---------------------------------------------------------------
    def as_path(self, points):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        return msg

    def publish_plan(self, odom_points):
        if len(odom_points):
            self.plan_pub.publish(self.as_path(self.to_map(odom_points)))

    def publish_marks(self, mx, my, path, target, off, mode):
        now = self.now()
        if now - self.last_status > 0.5:
            self.last_status = now
            self.publish_status(mx, my, off, mode)
        if now - self.last_marker > 0.2:
            self.last_marker = now
            self.trail.append((mx, my))
            self.trail_pub.publish(self.as_path(self.trail[-3000:]))
            mark = Marker()
            mark.header.frame_id = 'map'
            mark.header.stamp = self.get_clock().now().to_msg()
            mark.ns, mark.id = 'carrot', 0
            mark.type, mark.action = Marker.SPHERE, Marker.ADD
            j = min(target, len(path) - 1)
            mark.pose.position.x = float(path[j, 0])
            mark.pose.position.y = float(path[j, 1])
            mark.pose.position.z = 0.15
            mark.pose.orientation.w = 1.0
            mark.scale.x = mark.scale.y = mark.scale.z = 0.28
            mark.color = ColorRGBA(r=1.0, g=0.75, b=0.0, a=1.0)
            mark.lifetime = Duration(sec=2)
            self.carrot_pub.publish(mark)
            point = PointStamped()
            point.header = mark.header
            point.point.x, point.point.y, point.point.z = (
                mark.pose.position.x, mark.pose.position.y, 0.15)
            self.carrot_point_pub.publish(point)
        if now - self.last_log > 15.0:
            self.last_log = now
            self.get_logger().info(
                '%5.0f s | point %4d/%d | %.1f m | (%.2f, %.2f) | %.2f m off route '
                '| vx %.2f wz %+.2f | %s%s | MPPI %d%% of cycles, no plan %d%%'
                % (now - self.started, self.index, len(self.route), self.travelled,
                   mx, my, off, self.command[0], self.command[1], mode,
                   ' (detour)' if self.detour is not None else '',
                   round(100.0 * self.mppi_cycles / max(1, self.cycles)),
                   round(100.0 * self.stuck_cycles / max(1, self.cycles))))
            self.cycles = self.mppi_cycles = self.stuck_cycles = 0

    def publish_status(self, mx, my, off, mode):
        """Everything an operator watching the twin needs, as JSON at 2 Hz."""
        score = 1.0 - math.sqrt(max(0.0, self.pose_var))
        status = {
            'mode': mode,
            'detour': self.detour is not None,
            'point': int(self.index),
            'points': int(len(self.route)),
            'progress_pct': round(100.0 * self.index / max(1, len(self.route) - 1), 1),
            'travelled_m': round(self.travelled, 1),
            'elapsed_s': round(self.now() - self.started, 0) if self.started else 0,
            'map_x': round(mx, 2), 'map_y': round(my, 2),
            'off_route_m': round(off, 2),
            'cmd_v': round(self.command[0], 2), 'cmd_w': round(self.command[1], 2),
            'max_speed': self.vmax,
            'match_score': round(score, 2),
            'pose_trusted': self.pose_var <= self.max_pose_var,
            'nearest_m': self.nearest_by_source(),
            'arc_block': getattr(self, 'arc_block', None),
            'people': [{'label': q[3], 'score': round(q[4], 2)} for q in self.people
                       if self.now() - q[0] < self.people_memory],
            'perception_age_s': round(min(self.stale(), 99.0), 2),
            'odom_topic': self.odom_topic,
            'mppi_backend': self.mppi.backend(),
            'plan_hz': round(getattr(self, 'plan_hz', 0.0), 1),
            'plan_ms': round(getattr(self, 'plan_ms', 0.0), 1),
            'pose_var': round(self.pose_var, 3),
            'mppi_samples': int(self.mppi.samples),
        }
        self.status_pub.publish(String(data=json.dumps(status)))

    def stop(self, why):
        self.finished = True
        for _ in range(10):
            self.cmd_pub.publish(Twist())
        elapsed = max(1.0, self.now() - (self.started or self.now()))
        self.get_logger().info('%s: point %d/%d, %.1f m in %.0f s -> %.2f m/s'
                               % (why, self.index, len(self.route), self.travelled,
                                  elapsed, self.travelled / elapsed))


def main(args=None):
    rclpy.init(args=args)
    node = TourDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop('interrupted')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
