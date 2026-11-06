"""Validate selected vision targets before they can guide an arm approach."""

import math

from rclpy.time import Time

from flower_geometry import Transform, approach_point, flower_normal


def selected_target(message, frame, standoff_m, now_s, max_age_s,
                    min_quality=0.05, min_confidence=0.35, max_blocking=40,
                    check_motion_eligibility=True):
    """Return contact, standoff and actual observation time; raise on invalid data.

    Tracked messages are republished even when a flower is out of view. Their
    header is the current image time, whereas last_seen is the observation time.
    Reachability is advisory when unknown, and a known IK failure blocks motion.
    """
    header_s = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
    seen = float(message.last_seen)
    values = (seen, header_s, message.pose_quality, message.confidence,
              message.standoff_distance, now_s)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Non-finite target metadata")
    if message.header.frame_id != frame or message.id < 0:
        raise ValueError("Unexpected target frame or track ID")
    if seen <= 0 or header_s <= 0 or seen > header_s + 0.01:
        raise ValueError("Invalid observation timestamp")
    if not -0.1 <= now_s - seen <= max_age_s or not -0.1 <= now_s - header_s <= max_age_s:
        raise ValueError("Target has not been observed recently")
    if (message.stage != "open" or message.hits < 3
            or not min_quality <= message.pose_quality <= 1.0
            or not min_confidence <= message.confidence <= 1.0
            or (check_motion_eligibility and (not 0 <= message.blocking_points <= max_blocking
                                               or message.reachable not in (-1, 1)))):
        raise ValueError("Target quality, clearance or reachability rejected")
    if abs(message.standoff_distance - standoff_m) > 1e-5:
        raise ValueError("Vision and controller standoff settings disagree")
    p, q = message.contact_pose.position, message.contact_pose.orientation
    contact = Transform((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
    expected = approach_point(contact, standoff_m)
    p = message.standoff_pose.position
    point = (p.x, p.y, p.z)
    direction = message.approach_direction
    normal = flower_normal(contact)
    if (not all(math.isfinite(value) for value in (*point, direction.x, direction.y, direction.z))
            or math.dist(point, expected) > 1e-4
            or math.dist((direction.x, direction.y, direction.z), tuple(-n for n in normal)) > 1e-3):
        raise ValueError("Inconsistent stand-off position or approach direction")
    return contact, point, Time(nanoseconds=round(seen * 1e9))
