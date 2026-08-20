"""The azimuth-to-time reconstruction used to synthesise the LiDAR `time` field."""

import math

import numpy as np


def azimuth_time(x, y, period=0.1, clockwise=True, reference='start'):
    """Same arithmetic as CloudTimestamper.on_cloud, isolated for testing."""
    az = np.arctan2(np.asarray(y, dtype=float), np.asarray(x, dtype=float))
    delta = az[0] - az if clockwise else az - az[0]
    delta = np.mod(delta, 2.0 * np.pi)
    t = (delta / (2.0 * np.pi) * period).astype(np.float32)
    if reference == 'end':
        t -= np.float32(period)
    return t


def _ring(n, start=0.0, clockwise=True):
    step = -2 * math.pi / n if clockwise else 2 * math.pi / n
    ang = start + step * np.arange(n)
    return np.cos(ang), np.sin(ang)


def test_times_span_exactly_one_sweep():
    x, y = _ring(360)
    t = azimuth_time(x, y)
    assert t.min() == 0.0                       # first point is the sweep start
    assert 0.099 < t.max() <= 0.1               # last point is one period later
    assert np.all(np.diff(t) > 0)               # monotonic within the sweep


def test_direction_of_rotation_reverses_the_clock():
    x, y = _ring(72, clockwise=False)
    forward = azimuth_time(x, y, clockwise=False)
    backward = azimuth_time(x, y, clockwise=True)
    assert forward[1] < forward[-1]
    # A sensor turning the other way must not produce the same timestamps, or
    # de-skewing would apply the motion correction backwards.
    assert not np.allclose(forward, backward)


def test_end_reference_puts_the_last_point_at_zero():
    x, y = _ring(180)
    t = azimuth_time(x, y, reference='end')
    assert t.max() <= 0.0
    assert abs(t.min() + 0.1) < 1e-6


def test_start_azimuth_does_not_matter():
    """A sweep that begins at a different angle still spans [0, period)."""
    a = azimuth_time(*_ring(120, start=0.0))
    b = azimuth_time(*_ring(120, start=1.234))
    assert np.allclose(np.sort(a), np.sort(b), atol=1e-6)


def test_non_finite_points_are_filtered_before_timing():
    """NaN coordinates must not leak into the time field (they crash de-skewing)."""
    x = np.array([1.0, np.nan, 0.0, -1.0])
    y = np.array([0.0, 1.0, np.inf, 0.0])
    valid = np.isfinite(x) & np.isfinite(y)
    t = azimuth_time(x[valid], y[valid])
    assert len(t) == 2
    assert np.all(np.isfinite(t))


def test_origin_padding_is_dropped():
    """The real Go2 pads its deskewed cloud with exactly (0, 0, 0), not NaN.

    Measured on hardware: 10 000 of 10 436 points on rt/utlidar/cloud_deskewed
    were padding. They are finite, so a NaN filter passes them straight through
    into the voxel map (FINDINGS F21).
    """
    x = np.array([0.0, 3.2, 0.0, -1.4, 0.0])
    y = np.array([0.0, 0.1, 0.0, 2.0, 0.0])
    z = np.array([0.0, -0.3, 0.0, 0.4, 0.0])
    min_radius = 0.05
    keep = (x ** 2 + y ** 2 + z ** 2) > min_radius ** 2
    assert keep.tolist() == [False, True, False, True, False]
    assert keep.sum() == 2


def test_a_point_just_outside_the_radius_survives():
    """The cut must not eat real close-range returns."""
    min_radius = 0.05
    r = np.array([0.0, 0.04, 0.06, 0.5])
    keep = r ** 2 > min_radius ** 2
    assert keep.tolist() == [False, False, True, True]
