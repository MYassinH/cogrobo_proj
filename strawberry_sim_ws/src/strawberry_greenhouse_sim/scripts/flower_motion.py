"""Geometry and immutable targets for staged flower motion (no ROS dependency)."""

from dataclasses import dataclass
import math

from flower_geometry import Transform, approach_point, compose, inverse, multiply_quaternions, rotate

# Measured from PAL finger STL front (-0.21875), joint z=-0.01 and grasp z=-0.13.
PAL_GRIPPER_FRONT_OFFSET = (.09875, 0., 0.)


def norm(v):
    return math.hypot(*v)


def unit(v):
    length = norm(v)
    if not math.isfinite(length) or length < 1e-9:
        raise ValueError("Invalid direction")
    return tuple(x / length for x in v)


def orientation_error(a, b):
    dot = min(1., abs(sum(x * y for x, y in zip(a, b))))
    return 2 * math.acos(dot)


def pointing_orientation(current_q, inward):
    """Shortest rotation aligning arm_tool_link +X; preserve unconstrained roll."""
    a, b = unit(rotate(current_q, (1., 0., 0.))), unit(inward)
    dot = max(-1., min(1., sum(x*y for x, y in zip(a, b))))
    cross = (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
    if dot < -1 + 1e-8:
        reference = (0., 0., 1.) if abs(a[2]) < .9 else (0., 1., 0.)
        axis = unit((a[1]*reference[2]-a[2]*reference[1], a[2]*reference[0]-a[0]*reference[2], a[0]*reference[1]-a[1]*reference[0]))
        correction = (*axis, 0.)
    else:
        correction = (*cross, 1. + dot)
        length = norm(correction)
        correction = tuple(v/length for v in correction)
    return Transform((0., 0., 0.), multiply_quaternions(correction, current_q)).rotation


def slerp(a, b, fraction):
    dot = sum(x*y for x, y in zip(a, b))
    if dot < 0:
        b, dot = tuple(-v for v in b), -dot
    dot = min(1., dot)
    if dot > .9995:
        q = tuple((1-fraction)*x + fraction*y for x, y in zip(a, b))
    else:
        angle = math.acos(dot)
        q = tuple((math.sin((1-fraction)*angle)*x + math.sin(fraction*angle)*y)/math.sin(angle) for x, y in zip(a, b))
    return Transform((0., 0., 0.), q).rotation


def wrist_at_tip(point, wrist_q, wrist_from_tip):
    """Solve world<-wrist for a desired tip point and wrist orientation."""
    offset = rotate(wrist_q, wrist_from_tip.translation)
    return Transform(tuple(p-d for p, d in zip(point, offset)), wrist_q)


@dataclass(frozen=True)
class LockedFlower:
    id: int
    contact: Transform
    normal: tuple
    standoff: tuple
    last_seen: float
    diameter: float = 0.

    @classmethod
    def make(cls, flower_id, contact, distance, last_seen, diameter=0.):
        normal = unit(rotate(contact.rotation, (0., 0., 1.)))
        try:diameter=float(diameter)
        except (TypeError,ValueError):diameter=0.
        if not math.isfinite(diameter) or not 0.<=diameter<=.20:diameter=0.
        return cls(flower_id, contact, normal, approach_point(contact, distance), last_seen, float(diameter))

    def as_dict(self):
        return {"id": self.id, "position": list(self.contact.translation), "normal": list(self.normal),
                "standoff": list(self.standoff), "lastSeen": self.last_seen, "locked": True,
                "diameter": self.diameter}


def alignment_waypoints(point, start_q, end_q, wrist_from_tip, angle_step=.04):
    count = max(1, math.ceil(orientation_error(start_q, end_q) / angle_step))
    return [wrist_at_tip(point, slerp(start_q, end_q, i/count), wrist_from_tip) for i in range(1, count+1)]


def scale_trajectory_from_tip(trajectory, tip_poses, speed_mps, angular_speed=.2):
    """Uniformly slow a MoveIt-timed path using FK of the actual contact tip.

    A uniform scale preserves MoveIt's velocity/acceleration profile and avoids
    stop-and-go waypoints. The 25% margin covers interpolation between samples.
    """
    points = trajectory.joint_trajectory.points
    if len(points) < 2 or len(tip_poses) != len(points) or speed_mps <= 0:
        raise ValueError("Invalid FK trajectory")
    scale = 1.
    for previous, point, a, b in zip(points, points[1:], tip_poses, tip_poses[1:]):
        dt = point.time_from_start.sec - previous.time_from_start.sec + (point.time_from_start.nanosec - previous.time_from_start.nanosec)/1e9
        if dt <= 0 or any(not math.isfinite(v) for v in (*previous.positions, *point.positions)):
            raise ValueError("Invalid trajectory time or position")
        distance = norm(tuple(x-y for x,y in zip(a.translation,b.translation)))
        scale = max(scale, 1.25*distance/(dt*speed_mps),
                    1.25*orientation_error(a.rotation,b.rotation)/(dt*angular_speed))
    for point in points:
        stamp = round((point.time_from_start.sec + point.time_from_start.nanosec/1e9)*scale*1e9)
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(stamp,1_000_000_000)
        point.velocities = [v/scale for v in point.velocities]
        point.accelerations = [v/(scale*scale) for v in point.accelerations]
    return trajectory
