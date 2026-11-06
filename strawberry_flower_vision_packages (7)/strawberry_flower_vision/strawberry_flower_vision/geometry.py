"""Camera, transform and plane-fitting helpers. Pure NumPy, no ROS imports."""

from dataclasses import dataclass

import numpy as np


@dataclass
class CameraIntrinsics:
    """Pinhole intrinsics of a rectified image (Gazebo images have no distortion)."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_k(cls, k, width, height):
        k = np.asarray(k, dtype=float).reshape(3, 3)
        return cls(k[0, 0], k[1, 1], k[0, 2], k[1, 2], int(width), int(height))

    @classmethod
    def from_fov(cls, width, height, horizontal_fov_rad):
        """Gazebo camera model: square pixels, principal point at the image centre."""
        fx = (width / 2.0) / np.tan(horizontal_fov_rad / 2.0)
        return cls(fx, fx, (width - 1) / 2.0, (height - 1) / 2.0, width, height)

    def matrix(self):
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])

    def to_dict(self):
        return {"fx": self.fx, "fy": self.fy, "cx": self.cx, "cy": self.cy,
                "width": self.width, "height": self.height}

    @classmethod
    def from_dict(cls, data):
        return cls(data["fx"], data["fy"], data["cx"], data["cy"],
                   int(data["width"]), int(data["height"]))


def backproject(us, vs, depth, intr):
    """Pixel coordinates and metric depth -> Nx3 points in the optical frame."""
    us = np.asarray(us, dtype=float)
    vs = np.asarray(vs, dtype=float)
    z = np.asarray(depth, dtype=float)
    x = (us - intr.cx) * z / intr.fx
    y = (vs - intr.cy) * z / intr.fy
    return np.stack([x, y, z], axis=-1)


def project(points, intr):
    """Nx3 optical-frame points -> (u, v, z). Points behind the camera get NaN pixels."""
    points = np.atleast_2d(np.asarray(points, dtype=float))
    z = points[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = np.where(z > 1e-6, intr.fx * points[:, 0] / z + intr.cx, np.nan)
        v = np.where(z > 1e-6, intr.fy * points[:, 1] / z + intr.cy, np.nan)
    return u, v, z


def valid_depth(depth, near, far):
    """Mask of finite depth values within [near, far]."""
    with np.errstate(invalid="ignore"):
        return np.isfinite(depth) & (depth >= near) & (depth <= far)


# ----------------------------------------------------------------------------- transforms

def make_transform(rotation=None, translation=None):
    t = np.eye(4)
    if rotation is not None:
        t[:3, :3] = rotation
    if translation is not None:
        t[:3, 3] = translation
    return t


def apply_transform(t, points):
    points = np.atleast_2d(np.asarray(points, dtype=float))
    return points @ t[:3, :3].T + t[:3, 3]


def rotate(t, vectors):
    vectors = np.atleast_2d(np.asarray(vectors, dtype=float))
    return vectors @ t[:3, :3].T


def invert_transform(t):
    inv = np.eye(4)
    inv[:3, :3] = t[:3, :3].T
    inv[:3, 3] = -t[:3, :3].T @ t[:3, 3]
    return inv


def rpy_to_matrix(roll, pitch, yaw):
    """SDF/URDF convention: fixed-axis X, then Y, then Z (R = Rz Ry Rx)."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def matrix_to_rpy(r):
    pitch = np.arcsin(np.clip(-r[2, 0], -1.0, 1.0))
    if abs(np.cos(pitch)) > 1e-6:
        roll = np.arctan2(r[2, 1], r[2, 2])
        yaw = np.arctan2(r[1, 0], r[0, 0])
    else:  # gimbal lock
        roll = 0.0
        yaw = np.arctan2(-r[0, 1], r[1, 1])
    return float(roll), float(pitch), float(yaw)


def quaternion_to_matrix(q):
    """q = (x, y, z, w)."""
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quaternion(r):
    """Rotation matrix -> (x, y, z, w), w >= 0."""
    r = np.asarray(r, dtype=float)
    trace = np.trace(r)
    if trace > 0:
        s = 2.0 * np.sqrt(trace + 1.0)
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    q /= np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def frame_from_normal(normal, up=(0.0, 0.0, 1.0)):
    """Rotation whose +Z is `normal` and whose +X is as horizontal as possible.

    Flowers are close to rotationally symmetric, so roll about the normal is free.
    Fixing +X to the horizontal plane (relative to `up`) makes the frame repeatable
    from one image to the next, which keeps the published TF from spinning.
    """
    z = np.asarray(normal, dtype=float)
    z = z / np.linalg.norm(z)
    up = np.asarray(up, dtype=float)
    x = np.cross(up, z)
    if np.linalg.norm(x) < 1e-6:  # normal parallel to up: pick any horizontal axis
        x = np.cross((0.0, 1.0, 0.0), z) if abs(z[1]) < 0.9 else np.cross((1.0, 0.0, 0.0), z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def angle_between(a, b, sign_agnostic=False):
    """Angle in degrees between two vectors."""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    c = np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b))
    if sign_agnostic:
        c = abs(c)
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


# ----------------------------------------------------------------------------- planes

def fit_plane_svd(points):
    """Least-squares plane. Returns (centroid, unit normal, singular values)."""
    centroid = points.mean(axis=0)
    _, s, vt = np.linalg.svd(points - centroid, full_matrices=False)
    return centroid, vt[2], s


def fit_plane_ransac(points, threshold=0.004, iterations=60, rng=None, min_inlier_ratio=0.3):
    """RANSAC plane with SVD refinement.

    Returns (centroid, normal, inlier_mask) or None. The normal sign is arbitrary.
    """
    n = len(points)
    if n < 3:
        return None
    rng = np.random.default_rng(0) if rng is None else rng
    best_mask = None
    best_count = 0
    for _ in range(iterations):
        sample = points[rng.choice(n, 3, replace=False)]
        normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        dist = np.abs((points - sample[0]) @ normal)
        mask = dist < threshold
        count = int(mask.sum())
        if count > best_count:
            best_count = count
            best_mask = mask
    if best_mask is None or best_count < max(3, min_inlier_ratio * n):
        return None
    # Two refinement passes: fit on inliers, then recompute inliers from that fit.
    mask = best_mask
    for _ in range(2):
        centroid, normal, _ = fit_plane_svd(points[mask])
        new_mask = np.abs((points - centroid) @ normal) < threshold
        if new_mask.sum() < 3:
            break
        mask = new_mask
    centroid, normal, _ = fit_plane_svd(points[mask])
    return centroid, normal, mask


def ray_plane_intersection(ray_dir, plane_point, plane_normal, min_cos=0.15):
    """Intersect a ray from the optical origin with a plane. None if near-parallel."""
    ray_dir = np.asarray(ray_dir, dtype=float)
    ray_dir = ray_dir / np.linalg.norm(ray_dir)
    denom = float(np.dot(ray_dir, plane_normal))
    if abs(denom) < min_cos:
        return None
    t = float(np.dot(plane_point, plane_normal)) / denom
    if t <= 0:
        return None
    return t * ray_dir
