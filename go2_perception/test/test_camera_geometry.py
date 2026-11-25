#!/usr/bin/env python3
"""The camera's frame conventions, checked without a camera.

Every one of these is a mistake that would not crash anything: a flipped axis
puts obstacles on the wrong side of the robot, a wrong pitch turns the floor
into a wall. They are only visible as behaviour, which is exactly why they are
tested here rather than discovered on the robot.
"""

import math

import numpy as np
import pytest

from go2_perception import camera_geometry as cg


def test_optical_axes_map_to_body_axes():
    ext = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
    ahead = cg.optical_to_base(np.array([[0.0, 0.0, 2.0]]), ext)[0]
    right = cg.optical_to_base(np.array([[1.0, 0.0, 1.0]]), ext)[0]
    below = cg.optical_to_base(np.array([[0.0, 1.0, 1.0]]), ext)[0]
    assert np.allclose(ahead, [2.0, 0.0, 0.0])
    assert right[1] == pytest.approx(-1.0), 'optical +x (right) must be body -y'
    assert below[2] == pytest.approx(-1.0), 'optical +y (down) must be body -z'


def test_mount_translation_and_pitch():
    ext = {'x': 0.3, 'y': 0.0, 'z': 0.1, 'roll': 0.0, 'pitch': math.radians(20),
           'yaw': 0.0}
    p = cg.optical_to_base(np.array([[0.0, 0.0, 1.0]]), ext)[0]
    # Positive pitch tips the camera's nose down: a point a metre ahead of the
    # lens ends up below the lens.
    assert p[0] == pytest.approx(0.3 + math.cos(math.radians(20)), abs=1e-6)
    assert p[2] == pytest.approx(0.1 - math.sin(math.radians(20)), abs=1e-6)


def test_depth_image_back_projection():
    depth = np.zeros((4, 6))
    depth[2, 3] = 1.5                  # the principal point
    depth[2, 5] = 2.0                  # two pixels right of it
    pts = cg.depth_to_optical(depth, fx=100.0, fy=100.0, cx=3.0, cy=2.0)
    assert len(pts) == 2
    centre = pts[np.argmin(pts[:, 0])]
    side = pts[np.argmax(pts[:, 0])]
    assert np.allclose(centre, [0.0, 0.0, 1.5])
    assert side[0] == pytest.approx(2.0 * 2.0 / 100.0)


def test_level_undoes_body_pitch():
    # A floor point 1.5 m ahead, seen from a body pitched 6 deg nose-up, reads
    # 0.16 m too high -- the obstacle the robot used to brake for.
    pitch = math.radians(6)
    floor = np.array([[1.5, 0.0, -0.31]])
    tilted = floor @ cg.rpy_matrix(0.0, pitch, 0.0)       # world -> tilted body
    assert tilted[0, 2] > -0.20
    fixed = cg.level(tilted, 0.0, pitch)
    assert fixed[0, 2] == pytest.approx(-0.31, abs=1e-6)


def test_obstacle_band_drops_floor_and_body():
    pts = np.array([[1.0, 0.0, -0.31],     # floor
                    [1.0, 0.0, 0.10],      # a box
                    [0.15, 0.0, 0.10],     # too close: the body / near limit
                    [1.0, 0.0, 1.20]])     # a lintel
    out = cg.obstacle_points(pts, z_low=-0.15, z_high=0.5, r_min=0.25, r_max=4.0,
                             voxel=0.05)
    assert len(out) == 1 and out[0][2] == pytest.approx(0.10)


@pytest.mark.parametrize('roll,pitch,height', [(0.0, 0.25, 0.42),
                                               (0.04, 0.35, 0.38),
                                               (-0.03, 0.10, 0.45)])
def test_mount_recovered_from_the_floor(roll, pitch, height):
    rng = np.random.default_rng(1)
    # Floor points in a level world frame whose origin is directly below the
    # camera, then expressed in the camera's frame.
    xy = rng.uniform([0.4, -1.5], [3.5, 1.5], (3000, 2))
    world = np.column_stack([xy, np.full(len(xy), -height)])
    world[:, 2] += rng.normal(0.0, 0.004, len(world))       # depth noise
    r = cg.rpy_matrix(roll, pitch, 0.0)                     # world <- camera
    camera = world @ r                                      # camera <- world
    fit = cg.fit_plane(camera, rng=rng)
    assert fit is not None
    normal, offset, _ = fit
    base_height = 0.32
    mount = cg.mount_from_floor(normal, offset, base_height)
    assert mount['pitch'] == pytest.approx(pitch, abs=math.radians(0.5))
    assert mount['roll'] == pytest.approx(roll, abs=math.radians(0.5))
    assert mount['z'] == pytest.approx(height - base_height, abs=0.01)


def test_quaternion_round_trip():
    r = cg.rpy_matrix(0.1, -0.4, 1.2)
    x, y, z, w = cg.quaternion_from_matrix(r)
    q = np.array([w, x, y, z])
    assert np.linalg.norm(q) == pytest.approx(1.0)
    rebuilt = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    assert np.allclose(rebuilt, r, atol=1e-9)
    assert cg.matrix_rpy(r) == pytest.approx((0.1, -0.4, 1.2))


def test_extrinsic_file_round_trip(tmp_path):
    path = str(tmp_path / 'cam.txt')
    ext = {'x': 0.31, 'y': -0.01, 'z': 0.07, 'roll': 0.01, 'pitch': 0.22, 'yaw': -0.03}
    cg.save_extrinsic(path, ext, note='test')
    back = cg.load_extrinsic(path)
    assert back['calibrated'] is True
    for key, value in ext.items():
        assert back[key] == pytest.approx(value, abs=1e-5)
    missing = cg.load_extrinsic(str(tmp_path / 'nope.txt'))
    assert missing['calibrated'] is False and missing['x'] == cg.DEFAULT_EXTRINSIC['x']


def test_vision_msgs_helpers_on_this_release():
    vision_msgs = pytest.importorskip('vision_msgs.msg')
    det = vision_msgs.Detection2D()
    cg.set_center(det.bbox, 12.0, 34.0)
    assert cg.get_center(det.bbox) == (12.0, 34.0)
    hyp = vision_msgs.ObjectHypothesisWithPose()
    cg.set_hypothesis(hyp, 'person', 0.9)
    assert cg.get_hypothesis(hyp) == ('person', pytest.approx(0.9))
