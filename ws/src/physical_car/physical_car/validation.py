"""Strict planar map pose validation for hardware initialization and relay."""
import math


def valid_pose(msg, now, max_age=0.5):
    p = msg.pose.pose if hasattr(msg.pose, 'pose') else msg.pose
    q = p.orientation
    values = (p.position.x, p.position.y, p.position.z, q.x, q.y, q.z, q.w)
    age = now - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9
    return (msg.header.frame_id == 'map' and 0 <= age <= max_age and
            all(math.isfinite(v) for v in values) and abs(p.position.z) < 0.2 and
            abs(q.x) < 0.05 and abs(q.y) < 0.05 and
            abs(sum(v*v for v in (q.x, q.y, q.z, q.w)) - 1) < 0.01)
