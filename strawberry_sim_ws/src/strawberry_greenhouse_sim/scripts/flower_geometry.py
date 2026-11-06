"""Rigid transforms and flower approach geometry; T_a_b maps b into a."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Transform:
    translation: tuple  # metres, (x, y, z)
    rotation: tuple  # quaternion (x, y, z, w)

    def __post_init__(self):
        if len(self.translation) != 3 or len(self.rotation) != 4:
            raise ValueError("Expected a 3D translation and xyzw quaternion")
        if not all(math.isfinite(x) for x in (*self.translation, *self.rotation)):
            raise ValueError("Transform contains a non-finite value")
        length = math.hypot(*self.rotation)
        if length < 1e-9:
            raise ValueError("Quaternion has zero length")
        object.__setattr__(self, "rotation", tuple(x / length for x in self.rotation))


def rotate(q, v):
    """Rotate a vector by a unit xyzw quaternion."""
    x, y, z, w = q
    vx, vy, vz = v
    tx, ty, tz = (2 * (y * vz - z * vy),
                  2 * (z * vx - x * vz),
                  2 * (x * vy - y * vx))
    return (vx + w * tx + y * tz - z * ty,
            vy + w * ty + z * tx - x * tz,
            vz + w * tz + x * ty - y * tx)


def multiply_quaternions(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def compose(a, b):
    """Return T_a_c = T_a_b @ T_b_c."""
    rotated = rotate(a.rotation, b.translation)
    return Transform(tuple(x + y for x, y in zip(a.translation, rotated)),
                     multiply_quaternions(a.rotation, b.rotation))


def inverse(transform):
    x, y, z, w = transform.rotation
    inverse_rotation = (-x, -y, -z, w)
    return Transform(rotate(inverse_rotation, tuple(-x for x in transform.translation)),
                     inverse_rotation)


def flower_normal(flower_pose):
    """The flower's local +Z points outward toward the approach side."""
    return rotate(flower_pose.rotation, (0.0, 0.0, 1.0))


def approach_point(flower_pose, standoff_m):
    if not math.isfinite(standoff_m) or standoff_m < 0:
        raise ValueError("Standoff must be finite and non-negative")
    return tuple(p + standoff_m * n for p, n in
                 zip(flower_pose.translation, flower_normal(flower_pose)))


def distances_ee_to_flower(ee_from_flower):
    """Return Euclidean, signed normal standoff, and lateral distance in metres.

    Positive standoff means the tool is on the outward side of the flower.
    """
    p = ee_from_flower.translation  # vector from tool origin to flower
    n = flower_normal(ee_from_flower)
    euclidean = math.sqrt(sum(x * x for x in p))
    axial = -sum(x * y for x, y in zip(p, n))
    lateral = math.sqrt(sum((x + axial * y) ** 2 for x, y in zip(p, n)))
    return euclidean, axial, lateral
