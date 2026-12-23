"""The transform arithmetic behind map -> odom in the digital twin.

A sign slip in a quaternion product does not crash anything: the twin simply
drives the wrong way on the map, which is the very symptom being debugged on
the real robot. So the algebra is pinned down here.
"""

import math

import pytest

from go2_bringup.twin_tf import compose, inverse, yaw_of


def pose(x, y, yaw_deg, z=0.0):
    h = math.radians(yaw_deg) / 2.0
    return ((x, y, z), (0.0, 0.0, math.sin(h), math.cos(h)))


def assert_pose_equal(a, b, tol=1e-9):
    (ta, qa), (tb, qb) = a, b
    assert ta == pytest.approx(tb, abs=tol)
    # q and -q are the same rotation.
    sign = 1.0 if sum(x * y for x, y in zip(qa, qb)) >= 0 else -1.0
    assert qa == pytest.approx(tuple(sign * v for v in qb), abs=tol)


def test_inverse_undoes_compose():
    a = pose(1.2, -0.4, 73.0, z=0.3)
    identity = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    assert_pose_equal(compose(a, inverse(a)), identity)
    assert_pose_equal(compose(inverse(a), a), identity)


def test_translation_is_rotated_by_the_parent():
    # Facing +y, one metre "forward" in the child lands at +y in the parent.
    turned = pose(0.0, 0.0, 90.0)
    forward = pose(1.0, 0.0, 0.0)
    t, _ = compose(turned, forward)
    assert t == pytest.approx((0.0, 1.0, 0.0), abs=1e-9)


def test_map_odom_reproduces_the_localised_pose():
    # What twin_tf does: map->odom = (map->base) * (odom->base)^-1. Composing it
    # back with odometry must give exactly the pose localisation reported.
    odom_base = pose(2.0, 0.5, 30.0)
    map_base = pose(-1.0, 4.0, 120.0)
    map_odom = compose(map_base, inverse(odom_base))
    assert_pose_equal(compose(map_odom, odom_base), map_base)
    assert math.degrees(yaw_of(map_odom[1])) == pytest.approx(90.0)


def test_yaw_wraps_past_180():
    assert math.degrees(yaw_of(pose(0, 0, 190.0)[1])) == pytest.approx(-170.0)
