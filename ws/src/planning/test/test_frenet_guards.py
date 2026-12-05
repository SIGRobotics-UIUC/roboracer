"""frenet_state_node input checks (pure; the node itself needs rclpy and runs in the image)."""
import math

import pytest

from planning.frenet_guards import odom_rejection, pose_rejection

IDENTITY = (0.0, 0.0, 0.0, 1.0)
NOW = 100.0


def ok(**kw):
    args = dict(frame_id='map', x=1.0, y=2.0, quat=IDENTITY, stamp=NOW - 0.01, now=NOW, max_age=0.25)
    args.update(kw)
    return pose_rejection(**args)


def test_fresh_map_pose_is_accepted():
    assert ok() is None


@pytest.mark.parametrize('kw, word', [
    ({'frame_id': 'odom'}, 'frame'),
    ({'frame_id': ''}, 'frame'),
    ({'x': float('nan')}, 'non-finite'),
    ({'y': float('inf')}, 'non-finite'),
    ({'quat': (0.0, 0.0, float('nan'), 1.0)}, 'non-finite'),
    ({'stamp': 0.0}, 'no stamp'),
    ({'stamp': NOW - 1.0}, 'from now'),
    ({'stamp': NOW + 1.0}, 'from now'),   # a future stamp is as wrong as an old one
    ({'quat': (0.0, 0.0, 0.0, 0.0)}, 'norm'),
    ({'quat': (0.0, 0.0, 0.0, 1.5)}, 'norm'),
])
def test_bad_pose_is_refused_with_a_reason(kw, word):
    reason = ok(**kw)
    assert reason is not None and word in reason


def test_pose_age_limit_is_inclusive_at_max_age():
    assert ok(stamp=NOW - 0.25) is None
    assert ok(stamp=NOW - 0.2501) is not None


def test_odometry_must_exist_and_be_fresh():
    assert odom_rejection(False, 0.0, NOW, 0.5) == 'no odometry yet'
    assert odom_rejection(True, NOW - 0.1, NOW, 0.5) is None
    assert 'from now' in odom_rejection(True, NOW - 0.6, NOW, 0.5)


def test_no_speed_is_not_reported_as_zero():
    # before the first odometry message the node must publish nothing, not speed 0 with a fresh stamp
    assert odom_rejection(False, math.nan, NOW, 0.5) is not None
