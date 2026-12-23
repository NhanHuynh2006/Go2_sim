#!/usr/bin/env python3
"""Hold the real Go2 on a map it made earlier (tools/scan_map.sh -> <name>.pcd).

    ros2 run go2_localization map_localizer --ros-args -p map_pcd:=$HOME/go2_maps/lab.pcd

The robot's own odometry (/go2/odom, from rt/utlidar/robot_odom) is smooth and
good for a minute; what it cannot know is where on the map it started, and it
drifts ~1 % of the distance walked. This node fixes both, and nothing else:

* the last `window` seconds of L1 sweeps are placed with the odometry, cut to
  the structure band (walls, columns - not the floor), and matched against the
  map in x, y and yaw (go2_localization/scan_match.py) twice a second;
* the result is published as map -> odom, as nav_msgs/Odometry on
  /go2/localization/map_odom (frame map, child odom). twin_tf turns it into TF,
  so the twin, Nav2 and RViz all see the robot on the map;
* at start-up, and whenever RViz sends a "2D Pose Estimate" (/initialpose), the
  heading is not trusted: every heading within `init_search_xy` of the guess is
  tried. On the recorded walk this found the pose from 180 deg off to 3.5 cm.

Frames: the cloud arrives in the L1's sensor frame (`utlidar`); the extrinsic to
base_link is the one measured on the robot (scan_match.R_BASE_LIDAR). The map's
origin is where the mapping walk started, so the default initial guess (0, 0,
0) means "the robot is back where it started the walk".
"""

# array.array, not bytes: on Foxy, assigning bytes to a uint8[] message field
# validates every element in Python -- measured 182 ms for one 640x480 colour
# image, against 0.2 ms for array.array. It held the camera to 3 Hz.
import array
import math
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String

from go2_localization.scan_match import (R_BASE_LIDAR, T_BASE_LIDAR, PlanarMap, apply,
                                         global_match, match, outside_body, se2, se2_params,
                                         voxel_down)


def read_pcd(path):
    """x y z of a binary or ascii PCD with float x/y/z fields."""
    with open(path, 'rb') as f:
        raw = f.read()
    end = raw.index(b'DATA ')
    header = raw[:end].decode(errors='replace').split('\n')
    fields = sizes = types = None
    count = None
    for line in header:
        parts = line.split()
        if not parts:
            continue
        if parts[0] == 'FIELDS':
            fields = parts[1:]
        elif parts[0] == 'SIZE':
            sizes = [int(s) for s in parts[1:]]
        elif parts[0] == 'TYPE':
            types = parts[1:]
        elif parts[0] == 'POINTS':
            count = int(parts[1])
    data_line_end = raw.index(b'\n', end) + 1
    kind = raw[end:data_line_end].split()[1].decode()
    if kind == 'ascii':
        arr = np.loadtxt(raw[data_line_end:].decode().splitlines(), ndmin=2)
        return arr[:, [fields.index(a) for a in 'xyz']]
    if kind != 'binary':
        raise ValueError(f'{path}: only binary and ascii PCD are supported, not {kind}')
    fmt = {('F', 4): 'f4', ('F', 8): 'f8', ('U', 1): 'u1', ('U', 2): 'u2', ('U', 4): 'u4',
           ('I', 1): 'i1', ('I', 2): 'i2', ('I', 4): 'i4'}
    dtype = np.dtype([(n, fmt[(t, s)]) for n, t, s in zip(fields, types, sizes)])
    arr = np.frombuffer(raw[data_line_end:data_line_end + count * dtype.itemsize], dtype=dtype)
    return np.stack([arr['x'], arr['y'], arr['z']], 1).astype(np.float64)


def find_floor(z, bin_size=0.02):
    """Height of the most populated horizontal layer in the lower half of the
    map: on a walk the floor is by far the largest surface."""
    low = z[z < np.median(z)]
    if low.size == 0:
        return float(np.median(z))
    # Explicit edges, not a bin count. Letting numpy derive the edges from a
    # count trips an internal broadcast error on some numpy builds ("operands
    # could not be broadcast together with shapes (729,) (730,)") when the
    # count and the data range disagree in the last ulp, and the node dies at
    # startup.
    lo, hi = float(low.min()), float(low.max())
    edges = np.arange(lo, hi + bin_size, bin_size) if hi > lo else np.array([lo, lo + bin_size])
    if edges.size < 2:
        return lo
    hist, edges = np.histogram(low, bins=edges)
    k = int(np.argmax(hist))
    return 0.5 * (edges[k] + edges[k + 1])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def cloud_xyz(msg):
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = raw[:(len(raw) // msg.point_step) * msg.point_step].reshape(-1, msg.point_step)
    off = {f.name: f.offset for f in msg.fields}
    return np.stack([rows[:, off[a]:off[a] + 4].copy().view(np.float32).ravel()
                     for a in 'xyz'], 1).astype(np.float64)


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class MapLocalizer(Node):

    def __init__(self):
        super().__init__('map_localizer')
        p = self.declare_parameter
        path = p('map_pcd', '').value
        if not path:
            raise SystemExit('map_localizer needs -p map_pcd:=<map>.pcd (tools/scan_map.sh makes one)')
        self.map_frame = p('map_frame', 'map').value
        self.odom_frame = p('odom_frame', 'odom').value
        cloud_topic = p('cloud_topic', '/go2/lidar/points').value
        # true when the cloud is already in base_link -- e.g. /go2/lidar/merged
        # (L1 + Ouster, go2_perception lidar_merge) -- rather than the L1's frame.
        self.cloud_in_base = bool(p('cloud_in_base_link', False).value)
        odom_topic = p('odom_topic', '/go2/odom').value
        self.window = p('window', 2.0).value
        self.band = (p('band_low', 0.15).value, p('band_high', 1.5).value)
        self.blind = p('blind', 0.35).value
        self.max_range = p('max_range', 15.0).value
        self.min_fitness = p('min_fitness', 0.6).value
        self.init_search_xy = p('init_search_xy', 1.5).value
        self.init_min_fitness = p('init_min_fitness', 0.85).value
        self.wide_limit = int(p('whole_map_tries', 3).value)   # before giving up on it
        self.wide_tries = self.wide_limit
        self.wide_step = float(p('whole_map_step', 1.0).value)      # m between candidates
        self.wide_yaw_step = float(p('whole_map_yaw_step', 8.0).value)   # deg
        self.map_cloud_points = p('map_cloud_points', 400_000).value  # 3-D map for RViz
        self.min_travel = p('min_travel', 0.10).value      # m before a new match
        self.min_turn = p('min_turn', 3.0).value           # deg before a new match
        self.still_refresh = p('still_refresh', 10.0).value  # s between matches when still
        self.slip_xy = p('max_slip_xy', 0.04).value          # m of correction with no motion
        self.slip_yaw = p('max_slip_yaw', 1.0).value         # deg of correction with no motion
        self.slip_frac = p('max_slip_fraction', 0.15).value  # plus this share of the motion
        init = (p('init_x', 0.0).value, p('init_y', 0.0).value, p('init_yaw', 0.0).value)

        xyz = read_pcd(path)
        floor = p('floor_z', float('nan')).value
        self.floor_z = find_floor(xyz[:, 2]) if math.isnan(floor) else floor
        self.target = PlanarMap(xyz, self.floor_z, band=self.band)
        self.get_logger().info(
            f'{path}: {len(xyz)} points, floor at {self.floor_z:+.3f} m, '
            f'{len(self.target)} structure points to match against')

        self.odom = deque(maxlen=2000)              # (t, x, y, z, qx, qy, qz, qw), ~30 s
        self.sweeps = deque()                       # (t, (N, 2) structure points, odom frame)
        self.map_odom = None                        # 3x3 SE(2): map <- odom
        self.score = 0.0                            # quality of the last match
        self.z_offset = 0.0
        self.pending_init = init                    # (x, y, yaw) of the robot in the map
        self.recovering = False                     # pending_init came from losing track
        self.lost = 0
        self.last = {}
        self.last_fix = None                        # odom (x, y, yaw, t) at the last match
        self.floor_odom = None                      # floor height in the odom frame, measured

        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, odom_topic, self.on_odom, latest)
        # best effort: it takes both the bridge's reliable L1 cloud and
        # lidar_merge's best-effort one; a reliable subscriber gets nothing from
        # the latter.
        self.create_subscription(PointCloud2, cloud_topic, self.on_cloud,
                                 QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 1)
        self.pub = self.create_publisher(Odometry, '/go2/localization/map_odom', 10)
        self.pub_status = self.create_publisher(String, '/go2/localization/status', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_map = self.create_publisher(PointCloud2, '/go2/localization/map_points', latched)
        # The map as it really is, in 3-D, for RViz: the matcher's own points
        # are flattened to one height and make the twin look like a floor plan.
        self.pub_map3d = self.create_publisher(PointCloud2, '/go2/map/points', latched)
        self.map_xyz = xyz if len(xyz) <= self.map_cloud_points else xyz[
            np.random.default_rng(0).choice(len(xyz), self.map_cloud_points, replace=False)]
        self.pub_scan = self.create_publisher(PointCloud2, '/go2/localization/matched_scan', 2)
        self.publish_map_points()
        self.create_timer(1.0 / p('rate', 2.0).value, self.update)

    # -- inputs ------------------------------------------------------------

    def on_odom(self, msg):
        pp = msg.pose.pose
        q = pp.orientation
        self.odom.append((stamp_sec(msg.header.stamp), pp.position.x, pp.position.y,
                          pp.position.z, q.x, q.y, q.z, q.w))

    def odom_at(self, t):
        """(position, 3x3 rotation) of the base in the odom frame at time t."""
        if len(self.odom) < 2:
            return None
        ts = np.fromiter((o[0] for o in self.odom), float)
        if t < ts[0] - 0.2 or t > ts[-1] + 0.2:
            return None                              # no odometry for that moment
        i = int(np.clip(np.searchsorted(ts, t), 1, len(ts) - 1))
        a, b = np.array(self.odom[i - 1]), np.array(self.odom[i])
        f = float(np.clip((t - a[0]) / max(b[0] - a[0], 1e-6), 0.0, 1.0))
        qa, qb = a[4:], b[4:] if a[4:] @ b[4:] >= 0 else -b[4:]
        x, y, z, w = (qa * (1 - f) + qb * f) / np.linalg.norm(qa * (1 - f) + qb * f)
        rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        return a[1:4] * (1 - f) + b[1:4] * f, rot

    def on_cloud(self, msg):
        t = stamp_sec(msg.header.stamp)
        pose = self.odom_at(t)
        if pose is None:
            return
        pts = cloud_xyz(msg)
        r = np.linalg.norm(pts, axis=1)
        pts = pts[np.isfinite(r) & (r > self.blind) & (r < self.max_range)]
        # full 3-D placement, as the map was built: a 3 deg pitch left out
        # would put a wall 10 m away 0.5 m too high or low, out of the band
        pos, rot = pose
        base = pts if self.cloud_in_base else pts @ R_BASE_LIDAR.T + T_BASE_LIDAR
        in_odom = base[outside_body(base)] @ rot.T + pos
        # The floor, measured rather than assumed: the base stands 0.31 m up
        # when walking and 0.07 m lying down (seen on the robot after a
        # reboot), and a band placed from the base height alone missed by the
        # difference. Within 1.5 m of the robot the L1 sees mostly floor; the
        # densest 2 cm layer below the base is it.
        near = in_odom[np.hypot(in_odom[:, 0] - pos[0], in_odom[:, 1] - pos[1]) < 1.5, 2]
        below = near[near < pos[2]]
        if len(below) > 50:
            hist, edges = np.histogram(below, bins=np.arange(below.min(), below.max() + 0.02, 0.02))
            k = int(np.argmax(hist))
            floor = 0.5 * (edges[k] + edges[k + 1])
            self.floor_odom = floor if self.floor_odom is None else 0.8 * self.floor_odom + 0.2 * floor
        if self.floor_odom is None:
            return
        h = in_odom[:, 2] - self.floor_odom                 # height above the floor
        self.sweeps.append((t, in_odom[(h > self.band[0]) & (h < self.band[1]), :2]))
        while self.sweeps and self.sweeps[0][0] < t - self.window:
            self.sweeps.popleft()

    def on_initialpose(self, msg):
        pp = msg.pose.pose
        self.pending_init = (pp.position.x, pp.position.y, yaw_of(pp.orientation))
        self.get_logger().info('initial pose from RViz: (%.2f, %.2f) %.0f deg - searching all headings'
                               % (self.pending_init[0], self.pending_init[1],
                                  math.degrees(self.pending_init[2])))

    def search_whole_map(self, src):
        """Where on the whole map does this scan fit? (m, score, fitness, rmse).

        A coarse sweep of every standable spot and every heading on the
        likelihood field, then the ordinary matcher around the winner. It takes
        seconds, not milliseconds, so it runs only when the guess has already
        failed -- but it is what turns "carried to the other end of the site"
        from an operator problem into a pause.
        """
        pts = self.target.points
        lo, hi = pts.min(0) - 1.0, pts.max(0) + 1.0
        xs = np.arange(lo[0], hi[0], self.wide_step)
        ys = np.arange(lo[1], hi[1], self.wide_step)
        grid = np.stack(np.meshgrid(xs, ys, indexing='ij'), -1).reshape(-1, 2)
        # standable: not inside a wall, and not out in the unmapped beyond
        d, _ = self.target.tree.query(grid)
        cand = grid[(d > 0.5) & (d < 8.0)]
        if len(cand) == 0:
            return None
        rng = np.random.default_rng(0)
        sample = src if len(src) <= 200 else src[rng.choice(len(src), 200, replace=False)]
        sample = sample - sample.mean(0)
        t0 = time.monotonic()
        best = (-1.0, 0.0, 0.0, 0.0)
        for yaw in np.radians(np.arange(0.0, 360.0, self.wide_yaw_step)):
            c, s = math.cos(yaw), math.sin(yaw)
            turned = sample @ np.array([[c, s], [-s, c]])
            for k in range(0, len(cand), 2000):
                block = cand[k:k + 2000]
                score = self.target.score(turned[None, :, :] + block[:, None, :])
                j = int(np.argmax(score))
                if score[j] > best[0]:
                    best = (float(score[j]), float(block[j, 0]), float(block[j, 1]), float(yaw))
        self.get_logger().info('whole-map search: %d spots x %d headings in %.1f s, best score '
                               '%.2f at (%.1f, %.1f) %.0f deg'
                               % (len(cand), int(360 / self.wide_yaw_step),
                                  time.monotonic() - t0, best[0], best[1], best[2],
                                  math.degrees(best[3])))
        c, s = math.cos(best[3]), math.sin(best[3])
        centre = src.mean(0)
        rot = np.array([[c, -s], [s, c]])
        init = np.eye(3)
        init[:2, :2] = rot
        init[:2, 2] = np.array([best[1], best[2]]) - rot @ centre
        about = np.array([best[1], best[2]])
        return match(self.target, src, init, about, search_xy=1.0, search_yaw=math.radians(10))

    # -- the loop ----------------------------------------------------------

    def update(self):
        if not self.sweeps or not self.odom:
            self.status('waiting for /go2/lidar/points and /go2/odom '
                        '(bridge started with --lidar-rate 5?)')
            return
        src = voxel_down(np.vstack([s for _, s in self.sweeps]), 0.05)
        if len(src) < 50:
            self.status(f'only {len(src)} structure points in view - nothing to match')
            return
        _, ox, oy, oz, qx, qy, qz, qw = self.odom[-1]
        oyaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        robot_odom = np.array([ox, oy])

        if self.pending_init is not None:
            ix, iy, iyaw = self.pending_init
            # guess: the robot's current odom pose sits at (ix, iy, iyaw) in the map
            guess = se2(ix, iy, iyaw) @ np.linalg.inv(se2(ox, oy, oyaw))
            if self.recovering:
                # Lost while tracking: the heading is still known -- the
                # odometry's yaw drifts a fraction of a degree a minute -- so
                # search position widely but heading only nearby. Searching every
                # heading here accepted a 164 deg flip at fitness 0.75 in an open
                # hall on 2026-09-15 and sent the robot into a wall.
                m, score, fit, rmse = match(self.target, src, guess, np.array([ix, iy]),
                                            search_xy=self.init_search_xy,
                                            search_yaw=math.radians(20))
            else:
                m, score, fit, rmse = global_match(self.target, src, guess, np.array([ix, iy]),
                                                   self.init_search_xy)
            if fit < self.init_min_fitness and self.wide_tries > 0 and not self.recovering:
                # The guess was wrong, not just imprecise: someone carried the
                # robot, or put it down at the other end of the site. Search the
                # whole map once rather than tell the operator to go and click
                # in RViz.
                self.wide_tries -= 1
                found = self.search_whole_map(src)
                # A whole-map answer has to be convincing, not merely the best
                # of a bad lot: it is unconstrained, so a mediocre fit means the
                # robot is somewhere this map has never seen (2026-09-16: taken
                # indoors, it "found" itself in the yard at 0.61).
                if found is not None and found[2] >= 0.75:
                    m, score, fit, rmse = found
                elif found is not None:
                    self.get_logger().info('whole-map search found nothing convincing '
                                           '(best fitness %.2f): the robot is probably not '
                                           'on this map' % found[2])
            # Stricter than tracking: a first fix has no history to check it
            # against. Indoors on 2026-09-16 the search "localised" the robot on
            # the yard map at 0.62 and again at 0.83, and lost it seconds later
            # both times; walking the tour on either would have been blind.
            # A recovery keeps the heading and searches only nearby, so it cannot
            # land somewhere absurd; it needs less proof than a first fix. With
            # the first-fix bar here too, the robot lost track at the east end
            # of the yard and never got it back (2026-09-16).
            need = self.min_fitness + 0.1 if self.recovering else self.init_min_fitness
            if fit < need:
                if self.map_odom is not None:
                    self.score = 0.0                  # lost: tell the driver to stop
                    self.publish()
                self.status(f'global search failed (fitness {fit:.2f}) - is the robot inside '
                            'the map? Give it a 2D Pose Estimate in RViz')
                return
            self.wide_tries = self.wide_limit
            self.pending_init = None
            self.recovering = False
            self.lost = 0
            self.last_fix = (ox, oy, oyaw, self.get_clock().now().nanoseconds * 1e-9)
            self.accept(m, oz, score, fit, rmse, src, 'localised')
            return

        if self.map_odom is None:
            return
        # Match only after the robot has moved. Standing still on the real
        # robot, every 2 s window is the same view, and re-matching it moved the
        # estimate +-14 cm and +-4 deg around a robot that had not moved a
        # millimetre. AMCL gates its updates the same way.
        now = self.get_clock().now().nanoseconds * 1e-9
        gain = 0.5
        if self.last_fix is not None:
            fx, fy, fyaw, ft = self.last_fix
            moved = math.hypot(ox - fx, oy - fy)
            turned = abs(math.atan2(math.sin(oyaw - fyaw), math.cos(oyaw - fyaw)))
            if moved < self.min_travel and turned < math.radians(self.min_turn):
                if now - ft < self.still_refresh:
                    self.publish()
                    return
                gain = 0.2                            # standing still: a gentle refresh
        about = apply(self.map_odom, robot_odom[None])[0]
        m, score, fit, rmse = match(self.target, src, self.map_odom, about,
                                    search_xy=0.3, search_yaw=math.radians(5))
        if fit < 0.85 and now - getattr(self, 'last_wide', 0.0) > 3.0:
            self.last_wide = now
            # The estimate may be further off than the tracking window: when
            # the Go2 stands up its odometry yaw shifts several degrees, and on
            # 2026-09-15 fitness fell from 0.98 to 0.62 and stayed there, the
            # slip limit letting through 1 deg per update. A wider search that
            # finds a clearly better, near-perfect fit is taken in full.
            m2, score2, fit2, rmse2 = match(self.target, src, self.map_odom, about,
                                            search_xy=0.6, search_yaw=math.radians(15))
            if fit2 >= 0.9 and fit2 >= fit + 0.15:
                self.lost = 0
                self.last_fix = (ox, oy, oyaw, now)
                self.accept(m2, oz, score2, fit2, rmse2, src,
                            're-acquired (fitness %.2f -> %.2f)' % (fit, fit2))
                return
        if fit < self.min_fitness:
            self.lost += 1
            self.status(f'weak match (fitness {fit:.2f}), holding the last correction '
                        f'({self.lost} in a row)')
            if self.lost >= 10:                       # 5 s: search again around here
                x, y, yaw = se2_params(self.map_odom @ se2(ox, oy, oyaw))
                self.pending_init = (x, y, yaw)
                self.recovering = True
            # Publish how bad it is, not the score of the last good match: on
            # 2026-09-16 the tour kept walking for two minutes on a correction
            # the localiser had already lost, because every message still
            # carried score 0.8 from before the corner.
            self.score = min(self.score, fit)
            self.publish()
            return
        self.lost = 0
        # Half-way to the new estimate each update: on the replayed walk single
        # matches in featureless stretches of corridor jumped 23-28 cm and came
        # back next time; odometry is good enough for a second to not need them
        # in full.
        dx, dy, dth = se2_params(m @ np.linalg.inv(self.map_odom))
        dx, dy, dth = gain * dx, gain * dy, gain * dth
        # A correction can only be as large as the odometry could have got
        # wrong. Standing still on the real robot, the matcher slid the estimate
        # 3.3 m along a corridor that looks the same everywhere - with fitness
        # 0.98 the whole time - because scan matching alone cannot fix position
        # along a featureless corridor. The odometry drifts ~1 % of distance
        # travelled, so allow 15 % of it plus a few centimetres of noise.
        moved = math.hypot(ox - fx, oy - fy) if self.last_fix else 0.0
        turned = abs(math.atan2(math.sin(oyaw - fyaw), math.cos(oyaw - fyaw))) if self.last_fix else 0.0
        lim_xy = self.slip_xy + self.slip_frac * moved
        lim_yaw = math.radians(self.slip_yaw) + self.slip_frac * turned
        step = math.hypot(dx, dy)
        if step > lim_xy:
            dx, dy = dx * lim_xy / step, dy * lim_xy / step
        dth = max(-lim_yaw, min(lim_yaw, dth))
        m = se2(dx, dy, dth) @ self.map_odom
        self.last_fix = (ox, oy, oyaw, now)
        self.accept(m, oz, score, fit, rmse, src, 'tracking')

    def accept(self, m, odom_z, score, fit, rmse, src, state):
        jump = None
        if self.map_odom is not None:
            dx, dy, dth = se2_params(m @ np.linalg.inv(self.map_odom))
            jump = (math.hypot(dx, dy), math.degrees(dth))
        self.map_odom = m
        # floors line up: the twin lies on the map's floor when the robot lies down
        self.z_offset = self.floor_z - self.floor_odom if self.floor_odom is not None else -odom_z
        self.publish()
        x, y, yaw = se2_params(m)
        text = (f'{state}: map->odom ({x:+.2f}, {y:+.2f}, {math.degrees(yaw):+.1f} deg) '
                f'fitness {fit:.2f} rmse {100 * rmse:.1f} cm score {score:.2f}')
        if jump:
            text += f' | correction {100 * jump[0]:.1f} cm {jump[1]:+.2f} deg'
        self.status(text)
        self.score = score
        self.publish_scan(apply(m, src))

    # -- outputs -----------------------------------------------------------

    def publish(self):
        if self.map_odom is None:
            return
        x, y, yaw = se2_params(self.map_odom)
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.child_frame_id = self.odom_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.position.z = self.z_offset
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        # A consumer that drives the robot needs to know when this pose stopped
        # being trustworthy, and reading it out of the log text is not a
        # contract. A perfect match is centimetres; a failed one is metres.
        var = max(1e-4, (1.0 - min(1.0, self.score)) ** 2)
        for i in (0, 7, 35):
            msg.pose.covariance[i] = var
        self.pub.publish(msg)

    def status(self, text):
        # Every 5 s, or when the kind of message changes.
        kind = text.split(':')[0].split('(')[0]
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last.get('kind') != kind or now - self.last.get('t', 0) > 5.0:
            self.get_logger().info(text)
            self.last = {'kind': kind, 't': now}
        self.pub_status.publish(String(data=text))

    def cloud_msg(self, xy, z):
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.height, msg.width = 1, len(xy)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        msg.is_bigendian, msg.is_dense = False, True
        msg.point_step, msg.row_step = 12, 12 * len(xy)
        zz = z if np.ndim(z) else np.full(len(xy), z)
        msg.data = array.array('B', np.c_[xy, zz].astype(np.float32).tobytes())
        return msg

    def publish_map_points(self):
        # the structure the robot is matched against, drawn at knee height
        self.pub_map.publish(self.cloud_msg(self.target.points, self.floor_z + 0.4))
        self.pub_map3d.publish(self.cloud_msg(self.map_xyz[:, :2], self.map_xyz[:, 2]))

    def publish_scan(self, xy):
        self.pub_scan.publish(self.cloud_msg(xy, self.floor_z + 0.45))


def main():
    rclpy.init()
    node = MapLocalizer()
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
