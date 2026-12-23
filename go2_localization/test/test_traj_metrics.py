"""Unit tests for the trajectory metrics, on trajectories with known errors.

    python3 -m pytest go2_localization/test/test_traj_metrics.py -q
"""

import numpy as np
import pytest

from go2_localization import traj_metrics as tm


def straight_path(n=200, length=10.0):
    x = np.linspace(0.0, length, n)
    return np.column_stack([x, np.zeros(n)]), np.zeros(n)


def test_ate_of_a_constant_offset():
    gt, _ = straight_path()
    est = gt + np.array([0.0, 0.3])           # 30 cm to the left, everywhere
    stats, series = tm.ate(gt, est)
    assert stats['rmse'] == pytest.approx(0.3)
    assert stats['max'] == pytest.approx(0.3)
    assert np.allclose(series, 0.3)


def test_frenet_lateral_sign_and_magnitude():
    gt, _ = straight_path()
    est = gt + np.array([0.0, 0.25])          # left of a path heading +x
    fren, lateral, _ = tm.frenet_error(gt, est)
    assert fren['lat_rmse'] == pytest.approx(0.25, abs=1e-6)
    assert lateral.mean() > 0                  # left is positive

    est_right = gt - np.array([0.0, 0.25])
    _, lateral_right, _ = tm.frenet_error(gt, est_right)
    assert lateral_right.mean() < 0


def test_rpe_ignores_a_constant_offset():
    # A pure translation offset is a *global* error, not a relative one.
    gt, yaw = straight_path()
    est = gt + np.array([1.0, 1.0])
    res = tm.rpe(gt, yaw, est, yaw, 1.0)
    assert res['n'] > 0
    assert res['trans_rmse'] == pytest.approx(0.0, abs=1e-9)


def test_rpe_catches_a_scale_error():
    gt, yaw = straight_path(length=10.0)
    est = np.column_stack([gt[:, 0] * 1.1, gt[:, 1]])   # 10 % too fast
    res = tm.rpe(gt, yaw, est, yaw, 1.0)
    assert res['trans_rmse'] == pytest.approx(0.1, abs=0.02)


def test_path_length():
    gt, _ = straight_path(length=7.5)
    assert tm.path_length(gt) == pytest.approx(7.5)


def test_align_se2_removes_offset_and_rotation():
    gt, yaw = straight_path()
    theta = 0.4
    rot = np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
    est = (rot @ gt.T).T + np.array([3.0, -2.0])
    aligned, _ = tm.align_se2(gt, est)
    stats, _ = tm.ate(gt, aligned)
    assert stats['rmse'] == pytest.approx(0.0, abs=1e-6)


def test_wrap():
    # atan2 returns either end of the branch cut for +-pi; both are the same angle.
    assert abs(tm.wrap(np.array([3 * np.pi]))[0]) == pytest.approx(np.pi)
    assert abs(tm.wrap(np.array([-3 * np.pi]))[0]) == pytest.approx(np.pi)
    assert tm.wrap(np.array([0.5 * np.pi + 2 * np.pi]))[0] == pytest.approx(0.5 * np.pi)
    assert tm.wrap(np.array([-0.75 * np.pi - 2 * np.pi]))[0] == pytest.approx(-0.75 * np.pi)


def test_evaluate_end_to_end():
    n = 300
    t = np.linspace(0, 30, n)
    gt_x = np.linspace(0, 15, n)
    cols = {
        't': t,
        'gt_x': gt_x, 'gt_y': np.zeros(n), 'gt_z': np.zeros(n), 'gt_yaw': np.zeros(n),
        'ekf_x': gt_x + 0.1, 'ekf_y': np.full(n, 0.2), 'ekf_yaw': np.zeros(n),
        'ekf_age': np.zeros(n),
    }
    assert tm.sources(cols) == ['ekf']
    res = tm.evaluate(cols, 'ekf')
    assert res['ate']['rmse'] == pytest.approx(np.hypot(0.1, 0.2), abs=1e-6)
    assert res['coverage_pct'] == pytest.approx(100.0)
    assert res['path_length_m'] == pytest.approx(15.0)
    assert set(res['rpe']) == {'1m', '5m', '10m'}
