#!/usr/bin/env python3
"""Geometry for the RealSense on the real Go2, kept free of ROS and of the SDK.

Everything here is plain numpy, so the frame conventions that are easy to get
wrong -- optical versus body axes, levelling, the camera's mount -- can be
tested on a laptop with no camera attached. The nodes that use it
(realsense_node, camera_calibrate, detection_range) run on the robot.

Frames, following REP-103/REP-105:

* ``camera_*_optical_frame``: z forward, x right, y down (how pixels map).
* ``camera_link``: x forward, y left, z up (how the robot thinks).
* ``base_link``: the Go2's body. ``base_link -> camera_link`` is the mount,
  which on this robot is not known in advance and is measured by
  camera_calibrate rather than guessed.
"""

import math
import os

import numpy as np

# optical (z fwd, x right, y down) -> link (x fwd, y left, z up)
R_LINK_OPTICAL = np.array([[0.0, 0.0, 1.0],
                           [-1.0, 0.0, 0.0],
                           [0.0, -1.0, 0.0]])

# A guess for a camera on a front bracket, used only until the mount has been
# calibrated. Deliberately conservative: a camera assumed a little higher than
# it is reports the floor as slightly below the band, never as an obstacle.
DEFAULT_EXTRINSIC = {'x': 0.30, 'y': 0.0, 'z': 0.08,
                     'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}


def rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def matrix_rpy(r):
    pitch = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    roll = math.atan2(r[2, 1], r[2, 2])
    yaw = math.atan2(r[1, 0], r[0, 0])
    return roll, pitch, yaw


def quaternion_from_matrix(r):
    """(x, y, z, w) of a rotation matrix."""
    t = np.trace(r)
    if t > 0.0:
        s = 0.5 / math.sqrt(t + 1.0)
        return ((r[2, 1] - r[1, 2]) * s, (r[0, 2] - r[2, 0]) * s,
                (r[1, 0] - r[0, 1]) * s, 0.25 / s)
    i = int(np.argmax(np.diag(r)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(max(0.0, r[i, i] - r[j, j] - r[k, k] + 1.0)) * 2.0
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (r[j, i] + r[i, j]) / s
    q[k] = (r[k, i] + r[i, k]) / s
    q[3] = (r[k, j] - r[j, k]) / s
    return tuple(q)


def extrinsic_matrices(ext):
    """base_link <- camera_link, as (R, t)."""
    return (rpy_matrix(ext['roll'], ext['pitch'], ext['yaw']),
            np.array([ext['x'], ext['y'], ext['z']], float))


# -- the extrinsic file ------------------------------------------------------
#
# A flat "key: value" file rather than YAML, so the robot needs no parser
# beyond what ships with Python and a hand edit cannot break an indentation
# rule.

def load_extrinsic(path):
    ext = dict(DEFAULT_EXTRINSIC)
    ext['calibrated'] = False
    if not path or not os.path.exists(path):
        return ext
    for line in open(path):
        line = line.split('#', 1)[0].strip()
        if ':' not in line:
            continue
        key, value = [s.strip() for s in line.split(':', 1)]
        if key in DEFAULT_EXTRINSIC:
            ext[key] = float(value)
    ext['calibrated'] = True
    return ext


def save_extrinsic(path, ext, note='',
                   header='base_link -> camera_link for the RealSense on the Go2, '
                          'written by camera_calibrate'):
    with open(path, 'w') as fh:
        fh.write('# %s\n' % header)
        fh.write('# metres and radians\n')
        if note:
            for line in note.splitlines():
                fh.write('# %s\n' % line)
        for key in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
            fh.write('%s: %.5f\n' % (key, ext[key]))


# -- depth to points ---------------------------------------------------------

def depth_to_optical(depth_m, fx, fy, cx, cy, stride=1):
    """(H, W) depth in metres -> (N, 3) points in the optical frame, valid only."""
    d = depth_m[::stride, ::stride]
    rows, cols = np.nonzero(d > 0.0)
    z = d[rows, cols].astype(np.float64)
    u = cols * stride
    v = rows * stride
    return np.column_stack([(u - cx) * z / fx, (v - cy) * z / fy, z])


def optical_to_base(points, ext):
    """Optical-frame points into base_link through the mount."""
    r, t = extrinsic_matrices(ext)
    link = points @ R_LINK_OPTICAL.T
    return link @ r.T + t


def level(points, roll, pitch):
    """Undo the body's measured roll and pitch, so z means height again.

    The Go2 pitches a few degrees every stride. Without this, the floor a
    metre and a half ahead swings up into the obstacle band and the robot
    brakes for the ground it is walking on.

    The IMU's roll and pitch describe world <- body, so a body-frame point is
    brought level by that same rotation, Ry(pitch) Rx(roll). The first version
    applied the negated angles -- close to the inverse -- which doubled the
    error it was written to remove: a floor lifted 0.16 m came out 0.32 m high.
    """
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return points @ (ry @ rx).T


def voxel_down(points, size):
    if len(points) == 0:
        return points
    keys = np.floor(points / size).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(first)]


def obstacle_points(points_base, z_low, z_high, r_min, r_max, voxel):
    """The part of a levelled base_link cloud that a walking robot must avoid.

    Above z_low (so the floor and anything the Go2 steps over is left out),
    below z_high (so a door lintel is not a wall), and outside r_min (the
    camera's own view of the body, and the depth sensor's near limit).
    """
    if len(points_base) == 0:
        return points_base
    r = np.hypot(points_base[:, 0], points_base[:, 1])
    keep = ((points_base[:, 2] > z_low) & (points_base[:, 2] < z_high)
            & (r > r_min) & (r < r_max))
    return voxel_down(points_base[keep], voxel)


# -- calibration from the floor ----------------------------------------------

def fit_plane(points, iterations=200, tolerance=0.015, rng=None):
    """RANSAC plane: (unit normal, offset, inlier mask) with normal . p = offset."""
    rng = rng or np.random.default_rng(0)
    n = len(points)
    if n < 50:
        return None
    best_mask, best_count = None, 0
    for _ in range(iterations):
        a, b, c = points[rng.choice(n, 3, replace=False)]
        normal = np.cross(b - a, c - a)
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        mask = np.abs(points @ normal - normal @ a) < tolerance
        count = int(mask.sum())
        if count > best_count:
            best_count, best_mask = count, mask
    if best_mask is None:
        return None
    inliers = points[best_mask]
    centroid = inliers.mean(axis=0)
    _, _, vt = np.linalg.svd(inliers - centroid, full_matrices=False)
    normal = vt[2]
    offset = float(normal @ centroid)
    return normal, offset, best_mask


def mount_from_floor(floor_normal_link, floor_offset_link, base_height,
                     robot_roll=0.0, robot_pitch=0.0):
    """Camera height, roll and pitch in base_link from the floor it sees.

    `floor_normal_link` and `floor_offset_link` describe the floor in the
    camera_link frame (normal . p = offset). The floor is horizontal, and
    base_link is `base_height` above it, tilted by the body's own roll/pitch;
    that fixes three of the mount's six numbers exactly. x, y and yaw are
    invisible to a flat floor and come from matching against the LiDAR.
    """
    n = np.asarray(floor_normal_link, float)
    offset = float(floor_offset_link)
    # For a camera with roll r and pitch p (yaw does not change "up"), world up
    # in the camera_link frame is u = (-sin p, sin r cos p, cos r cos p), and
    # the floor h metres below it is the plane u . point = -h. RANSAC returns
    # the normal with either sign; a camera anywhere near level sees up with a
    # positive z component, so pick that sign.
    if n[2] < 0:
        n, offset = -n, -offset
    cam_pitch = math.asin(max(-1.0, min(1.0, -n[0])))
    cam_roll = math.atan2(n[1], n[2])
    camera_height = -offset            # distance from the camera down to the floor
    return {'z': camera_height - base_height,
            'roll': cam_roll - robot_roll,
            'pitch': cam_pitch - robot_pitch}


# -- vision_msgs across ROS 2 releases ---------------------------------------
#
# The robot runs Foxy (vision_msgs 2.0: bbox.center is a Pose2D with .x/.y and
# a hypothesis carries .id/.score directly). The laptop runs a current release
# (bbox.center.position.x, hypothesis.hypothesis.class_id). The same node has
# to write and read both.

def set_center(bbox, x, y):
    centre = bbox.center
    if hasattr(centre, 'position'):
        centre.position.x, centre.position.y = float(x), float(y)
    else:
        centre.x, centre.y = float(x), float(y)


def get_center(bbox):
    centre = bbox.center
    if hasattr(centre, 'position'):
        return float(centre.position.x), float(centre.position.y)
    return float(centre.x), float(centre.y)


def set_hypothesis(hyp, label, score):
    if hasattr(hyp, 'hypothesis'):
        hyp.hypothesis.class_id = str(label)
        hyp.hypothesis.score = float(score)
    else:
        hyp.id = str(label)
        hyp.score = float(score)


def get_hypothesis(hyp):
    if hasattr(hyp, 'hypothesis'):
        return hyp.hypothesis.class_id, float(hyp.hypothesis.score)
    return hyp.id, float(hyp.score)
