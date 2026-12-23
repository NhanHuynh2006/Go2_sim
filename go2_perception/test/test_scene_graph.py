"""Association and relation logic of the scene graph, without ROS."""

import json
import math

from go2_perception.scene_graph import TrackedObject


def test_running_mean_converges_to_the_truth():
    """Repeated noisy observations of one object average out, they do not drift."""
    obj = TrackedObject(0, 'stop sign', 4.2, 0.1, 0.9, 0.8, 0.0)
    truth = (4.0, 0.0, 0.9)
    noise = [(-0.2, 0.1, 0.0), (0.15, -0.05, 0.02), (-0.1, 0.0, -0.01), (0.1, 0.02, 0.0)]
    for i, (dx, dy, dz) in enumerate(noise, start=1):
        obj.update(truth[0] + dx, truth[1] + dy, truth[2] + dz, 0.7, float(i))
    assert obj.n == 5
    assert math.dist((obj.x, obj.y, obj.z), truth) < 0.12


def test_observation_count_and_score_are_tracked():
    obj = TrackedObject(3, 'sports ball', 1.0, 1.0, 0.2, 0.4, 10.0)
    obj.update(1.05, 0.98, 0.21, 0.9, 11.0)
    obj.update(0.99, 1.02, 0.19, 0.6, 12.0)
    assert obj.n == 3
    assert obj.score == 0.9          # best score wins, not the latest
    assert obj.first_seen == 10.0
    assert obj.last_seen == 12.0


def test_as_dict_is_json_friendly():
    obj = TrackedObject(1, 'stop sign', 4.0, 0.0, 0.9, 0.77, 5.0)
    d = obj.as_dict()
    json.dumps(d)                     # must not raise
    assert d['id'] == 1
    assert d['label'] == 'stop sign'
    assert d['position']['x'] == 4.0
