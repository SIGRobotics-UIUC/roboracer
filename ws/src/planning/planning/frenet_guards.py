"""Input checks for frenet_state_node, kept free of ROS so they run on the host.

A message that fails a check is not converted and nothing is published for it. Publishing a
Frenet state built from a stale, non-finite or foreign-frame pose would hand the overtaking
planners a confident wrong position; the consumers then see the topic go quiet instead.
AGENTS.md: a driving path stops on stale or invalid required inputs.
"""
import math

POSE_FRAME = 'map'


def pose_rejection(frame_id, x, y, quat, stamp, now, max_age, frame=POSE_FRAME):
    """Reason a pose must not be converted, or None.

    quat is (x, y, z, w). stamp and now are seconds on the same clock.
    """
    if frame_id != frame:
        return f'pose frame {frame_id!r}, expected {frame!r}'
    if not all(math.isfinite(v) for v in (x, y, stamp, *quat)):
        return 'non-finite pose'
    if stamp <= 0:
        return 'pose has no stamp'
    if abs(now - stamp) > max_age:
        return f'pose {now - stamp:+.2f} s from now (max {max_age:g} s)'
    norm = math.sqrt(sum(v * v for v in quat))
    if abs(norm - 1.0) > 0.1:
        return f'pose quaternion norm {norm:.3f}'
    return None


def odom_rejection(have_odom, stamp, now, max_age):
    """Reason the speed is unusable, or None. Without fresh odometry the speed is unknown, not zero."""
    if not have_odom:
        return 'no odometry yet'
    if abs(now - stamp) > max_age:
        return f'odometry {now - stamp:+.2f} s from now (max {max_age:g} s)'
    return None
