"""terrain_map.TerrainGrid on synthetic ground a LiDAR would see."""
import numpy as np

from go2_navigation.terrain_map import TerrainGrid

RNG = np.random.default_rng(0)


def ground(fn, noise=0.02, n=60000, extent=3.0):
    xy = RNG.uniform(-extent, extent, size=(n, 2))
    z = fn(xy[:, 0], xy[:, 1]) + RNG.normal(0, noise, n)
    return np.column_stack([xy, z])


def ahead(bad, x_from, x_to, half_width=0.4):
    return ((bad[:, 0] > x_from) & (bad[:, 0] < x_to) & (np.abs(bad[:, 1]) < half_width)).sum()


def test_flat_noisy_floor_is_all_traversable():
    g = TerrainGrid()
    bad, info = g.evaluate(ground(lambda x, y: np.zeros_like(x)), (0.0, 0.0), 0.0)
    assert len(bad) < 5, info                      # a handful of noise cells at most


def test_kerb_up_is_seen():
    g = TerrainGrid()
    bad, info = g.evaluate(ground(lambda x, y: np.where(x > 1.5, 0.16, 0.0)), (0.0, 0.0), 0.0)
    assert ahead(bad, 1.35, 1.65) > 10, info


def test_step_down_edge_is_seen():
    """Walking off a 20 cm ledge: the edge is flagged, the floor before it is not."""
    g = TerrainGrid()
    bad, info = g.evaluate(ground(lambda x, y: np.where(x > 1.2, -0.20, 0.0)), (0.0, 0.0), 0.0)
    assert ahead(bad, 1.05, 1.35) > 10, info
    assert ahead(bad, 0.4, 1.0) == 0, info


def test_pit_is_seen():
    """A 50 cm pit, 20 cm deep, in otherwise flat floor."""
    g = TerrainGrid()
    pit = lambda x, y: np.where((np.abs(x - 1.5) < 0.25) & (np.abs(y) < 0.25), -0.20, 0.0)   # noqa: E731
    bad, info = g.evaluate(ground(pit), (0.0, 0.0), 0.0)
    assert ahead(bad, 1.2, 1.8, half_width=0.3) > 20, info
    assert ahead(bad, 0.4, 1.0) == 0, info


def test_gentle_ramp_is_fine_and_tile_joints_are_not_obstacles():
    g = TerrainGrid()
    ramp = lambda x, y: np.clip(x, 0, None) * np.tan(np.radians(10))           # noqa: E731
    bad, info = g.evaluate(ground(ramp), (0.0, 0.0), 0.0)
    assert ahead(bad, 0.5, 2.5) < 5, info
    joints = lambda x, y: np.where((np.abs((x % 0.4) - 0.2) < 0.01), -0.015, 0.0)   # noqa: E731
    bad, info = g.evaluate(ground(joints, noise=0.015), (0.0, 0.0), 0.0)
    assert len(bad) < 10, info


def test_robot_footprint_is_ignored():
    g = TerrainGrid()
    pts = ground(lambda x, y: np.zeros_like(x))
    legs = np.column_stack([RNG.uniform(-0.3, 0.3, 500), RNG.uniform(-0.2, 0.2, 500),
                            RNG.uniform(0.0, 0.3, 500)])
    bad, _ = g.evaluate(np.vstack([pts, legs]), (0.0, 0.0), 0.0)
    assert not (np.hypot(bad[:, 0], bad[:, 1]) < 0.3).any()
