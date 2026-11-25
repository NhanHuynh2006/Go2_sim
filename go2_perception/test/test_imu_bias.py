"""The gyro bias estimator: what it learns while still, and what it ignores."""
import numpy as np

from go2_perception.imu_bias import Bias


def test_learns_the_offset_of_a_still_gyro():
    bias = Bias(seed=50)
    rng = np.random.default_rng(0)
    truth = np.array([0.012, -0.004, -0.0043])       # rad/s, like the OS1's
    for _ in range(200):
        bias.update(truth + rng.normal(0, 0.002, 3), still=True)
    assert bias.ready
    assert np.allclose(bias.value, truth, atol=0.001)


def test_ignores_samples_taken_while_moving():
    bias = Bias(seed=20)
    truth = np.array([0.0, 0.0, -0.005])
    for _ in range(40):
        bias.update(truth, still=True)
    learnt = bias.value.copy()
    for _ in range(500):                              # a long turn at 1 rad/s
        bias.update(np.array([0.0, 0.0, 1.0]), still=False)
    assert np.allclose(bias.value, learnt)


def test_follows_a_slow_drift_without_chasing_noise():
    bias = Bias(seed=20, alpha=0.01)
    for _ in range(20):
        bias.update(np.zeros(3), still=True)
    warm = np.array([0.0, 0.0, 0.01])
    for _ in range(2000):
        bias.update(warm, still=True)
    assert np.allclose(bias.value, warm, atol=0.001)
    rng = np.random.default_rng(1)
    before = bias.value.copy()
    for _ in range(50):
        bias.update(warm + rng.normal(0, 0.05, 3), still=True)
    assert np.linalg.norm(bias.value - before) < 0.01
