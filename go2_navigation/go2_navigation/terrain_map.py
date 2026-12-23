#!/usr/bin/env python3
"""Where the ground itself is unsafe: steps, curbs, drops and holes.

    ros2 run go2_navigation terrain_map        # /go2/lidar/merged -> /go2/terrain/untraversable

The obstacle band the planner used looks only *up*: anything between 0.17 and
0.8 m above the floor. A kerb edge, a step down, a ditch or a hole is below
that band and was invisible -- and on 2026-09-16 the robot pitched nose-down
by 28-42 deg twice. Field robots handle this with an elevation map and a
traversability estimate over it (Fankhauser et al.; Miki et al., "Elevation
Mapping for Locomotion and Navigation using GPU", IROS 2022; used by ANYmal in
the DARPA SubT finals). This is the minimal geometric version of that:

1. The last ``memory`` seconds of scans, placed in the odometry frame (which is
   gravity-aligned), are binned into a 2.5-D grid around the robot: per cell the
   lowest and highest point below knee height.
2. The ground under the robot is measured, not assumed: the median cell height
   in a ring around the feet.
3. A cell is untraversable when
   * it holds a **step**: heights inside its 3x3 neighbourhood (15 cm) differ by
     more than ``max_step`` (the Go2 steps up about 15 cm; 0.12 by default), or
   * it is a **drop**: its surface is more than ``max_drop`` below the ground
     the robot stands on, or
   * it is **too steep**: the height changes faster than ``max_slope`` over
     neighbouring cells.
   A cell needs ``min_points`` returns to count at all -- a lone noisy return is
   not a step.

The result goes out as points in base_link, the contract every obstacle source
of the tour driver already uses.

It will not see the joint between two tiles: 1-2 cm is inside the LiDARs'
noise. The Go2 walks over those; what tripped it there was the stop-and-start
gait, which cmd_smoother now removes.
"""

import array
import json
import math
import warnings
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String


class TerrainGrid:
    """The geometry, free of ROS so it can be tested on synthetic ground."""

    def __init__(self, size=6.0, res=0.05, max_step=0.12, max_drop=0.10,
                 max_slope_deg=30.0, min_points=3, knee=0.45, feet_ring=(0.35, 0.9)):
        self.size, self.res = size, res
        self.n = int(round(size / res))
        self.max_step, self.max_drop = max_step, max_drop
        self.max_slope = math.tan(math.radians(max_slope_deg))
        self.min_points = min_points
        self.knee = knee
        self.feet_ring = feet_ring

    def evaluate(self, points, robot_xy, ground_hint):
        """points (N, 3) in a gravity-aligned frame. Returns (untraversable xy (M, 2),
        info dict). ``ground_hint`` is the expected floor height there, used
        when too little of the floor under the robot is seen to measure it."""
        rx, ry = robot_xy
        half = self.size / 2.0
        x0, y0 = rx - half, ry - half
        ix = np.floor((points[:, 0] - x0) / self.res).astype(np.int64)
        iy = np.floor((points[:, 1] - y0) / self.res).astype(np.int64)
        inside = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        # only what could be ground or something to step on or into
        low = points[:, 2] < ground_hint + self.knee
        keep = inside & low
        ix, iy, z = ix[keep], iy[keep], points[keep, 2]
        cell = iy * self.n + ix
        count = np.bincount(cell, minlength=self.n * self.n)
        zsum = np.bincount(cell, weights=z, minlength=self.n * self.n)
        zmin = np.full(self.n * self.n, np.inf)
        np.minimum.at(zmin, cell, z)
        count, zmin = count.reshape(self.n, self.n), zmin.reshape(self.n, self.n)
        seen = count >= self.min_points
        # the cell's mean, not its max or min: with 2 cm of LiDAR noise the
        # extremes of a few returns wander by several centimetres, and over a
        # 3x3 neighbourhood that alone looked like steps on a flat floor
        surf = np.where(seen, zsum.reshape(self.n, self.n) / np.maximum(count, 1), np.nan)

        # ground under the robot: the median surface in a ring round the feet
        cy, cx = np.mgrid[0:self.n, 0:self.n]
        dist = np.hypot((cx + 0.5) * self.res - half, (cy + 0.5) * self.res - half)
        ring = seen & (dist > self.feet_ring[0]) & (dist < self.feet_ring[1])
        ground = float(np.median(surf[ring])) if ring.sum() >= 20 else ground_hint

        def shifted(a, dy, dx, k=1):
            pad = np.pad(a, k, constant_values=np.nan)
            return pad[k + dy:self.n + k + dy, k + dx:self.n + k + dx]

        # step: spread of surface heights over each 3x3 neighbourhood (15 cm)
        stack = np.stack([shifted(surf, dy, dx) for dy in (-1, 0, 1) for dx in (-1, 0, 1)])
        valid = np.isfinite(stack)
        hi = np.where(valid, stack, -np.inf).max(0)
        lo = np.where(valid, stack, np.inf).min(0)
        step = seen & (valid.sum(0) >= 4) & ((hi - lo) > self.max_step)
        # slope over 20 cm, not over one 5 cm cell, for the same reason
        k = 4
        grad = np.zeros_like(surf)
        for dy, dx in ((0, k), (k, 0)):
            g = np.abs(shifted(surf, dy, dx, k) - shifted(surf, -dy, -dx, k)) / (2 * k * self.res)
            grad = np.maximum(grad, np.where(np.isfinite(g), g, 0.0))
        steep = seen & (grad > self.max_slope) & ~step
        if steep.any():                            # a lone steep cell is noise
            sp = steep.astype(np.int32)
            neighbours = sum(np.nan_to_num(shifted(sp.astype(float), dy, dx)) for dy in (-1, 0, 1)
                             for dx in (-1, 0, 1)) - sp
            steep &= neighbours >= 2
        # drop: well below the ground *around it*, not below the robot's feet.
        # Measured on the yard, the floor 2.5 m ahead reads 10-15 cm higher or
        # lower than under the robot (gentle slopes, a degree of attitude error
        # at range), and "below the feet" flagged hundreds of cells of plain
        # floor. The local reference is the median of the ring 3-6 cells out.
        ring_vals = np.stack([shifted(surf, dy, dx, 6) for dy in (-6, -3, 0, 3, 6)
                              for dx in (-6, -3, 0, 3, 6) if max(abs(dy), abs(dx)) >= 3])
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)         # all-NaN rings: unseen
            local = np.nanmedian(ring_vals, axis=0)
        local = np.where(np.isfinite(local), local, ground)
        drop = seen & (surf < local - self.max_drop)
        # a wall's foot scatters returns below the floor (multipath, mixed
        # pixels); a drop next to a step is that, and the step is flagged anyway
        near_step = np.zeros_like(step)
        for dy in (-2, -1, 0, 1, 2):
            for dx in (-2, -1, 0, 1, 2):
                near_step |= np.nan_to_num(shifted(step.astype(float), dy, dx, 2)) > 0
        drop &= ~near_step
        if drop.any():                             # holes are areas, not single cells
            dp = drop.astype(float)
            drop &= sum(np.nan_to_num(shifted(dp, dy, dx)) for dy in (-1, 0, 1)
                        for dx in (-1, 0, 1)) >= 3
        bad = step | drop | steep
        # the robot's own footprint is where it stands, not terrain to judge
        bad &= dist > self.feet_ring[0]
        yy, xx = np.nonzero(bad)
        xy = np.column_stack([x0 + (xx + 0.5) * self.res, y0 + (yy + 0.5) * self.res])
        return xy, {'ground': round(ground, 3), 'steps': int(step.sum()), 'drops': int(drop.sum()),
                    'steep': int(steep.sum()), 'seen_cells': int(seen.sum())}


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def cloud_xyz(msg):
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = raw[:(len(raw) // msg.point_step) * msg.point_step].reshape(-1, msg.point_step)
    off = {f.name: f.offset for f in msg.fields}
    pts = np.stack([rows[:, off[a]:off[a] + 4].copy().view(np.float32).ravel() for a in 'xyz'], 1)
    return pts[np.isfinite(pts).all(1)].astype(np.float64)


def odom_pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return R, np.array([p.x, p.y, p.z])


class TerrainMap(Node):

    def __init__(self):
        super().__init__('terrain_map')
        p = self.declare_parameter
        p('cloud_topic', '/go2/lidar/merged')
        p('odom_topic', '/go2/odom/lio')
        p('output_topic', '/go2/terrain/untraversable')
        p('rate', 5.0)
        p('memory', 1.5)
        p('radius', 3.0)
        p('max_step', 0.12)
        p('max_drop', 0.10)
        p('max_slope_deg', 30.0)
        p('body_height', 0.32)
        g = lambda k: self.get_parameter(k).value                  # noqa: E731
        self.grid = TerrainGrid(size=2 * float(g('radius')), max_step=float(g('max_step')),
                                max_drop=float(g('max_drop')), max_slope_deg=float(g('max_slope_deg')))
        self.memory = float(g('memory'))
        self.body_height = float(g('body_height'))
        self.odom = deque(maxlen=200)
        self.scans = deque()
        be = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, str(g('odom_topic')), self.on_odom,
                                 QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(PointCloud2, str(g('cloud_topic')), self.on_cloud, be)
        self.pub = self.create_publisher(PointCloud2, str(g('output_topic')), be)
        self.pub_status = self.create_publisher(String, '/go2/terrain/status', 1)
        self.create_timer(1.0 / float(g('rate')), self.update)
        self.info = {}

    def on_odom(self, msg):
        self.odom.append((stamp_sec(msg.header.stamp), msg))

    def pose_at(self, t):
        if not self.odom:
            return None
        best = min(self.odom, key=lambda q: abs(q[0] - t))
        return odom_pose(best[1]) if abs(best[0] - t) < 0.1 else None

    def on_cloud(self, msg):
        t = stamp_sec(msg.header.stamp)
        pose = self.pose_at(t)
        if pose is None:
            return
        R, p = pose
        pts = cloud_xyz(msg)
        r = np.hypot(pts[:, 0], pts[:, 1])
        pts = pts[(r > 0.3) & (r < self.grid.size / 2 + 0.5) & (pts[:, 2] < 0.3)]
        self.scans.append((t, pts @ R.T + p))
        while self.scans and self.scans[0][0] < t - self.memory:
            self.scans.popleft()

    def update(self):
        if not self.scans or not self.odom:
            return
        R, p = odom_pose(self.odom[-1][1])
        pts = np.vstack([s for _, s in self.scans])
        bad, info = self.grid.evaluate(pts, (p[0], p[1]), p[2] - self.body_height)
        self.info = info
        # back into base_link, flat (z = 0): the tour driver's obstacle contract
        rel = np.column_stack([bad - p[:2], np.zeros(len(bad))])
        yaw = math.atan2(R[1, 0], R[0, 0])
        c, s = math.cos(-yaw), math.sin(-yaw)
        base = np.column_stack([c * rel[:, 0] - s * rel[:, 1], s * rel[:, 0] + c * rel[:, 1],
                                np.zeros(len(rel))])
        out = PointCloud2()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.height, out.width = 1, len(base)
        out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        out.is_bigendian, out.is_dense = False, True
        out.point_step, out.row_step = 12, 12 * len(base)
        out.data = array.array('B', base.astype(np.float32).tobytes())
        self.pub.publish(out)
        self.pub_status.publish(String(data=json.dumps(info)))


def main(args=None):
    rclpy.init(args=args)
    node = TerrainMap()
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
