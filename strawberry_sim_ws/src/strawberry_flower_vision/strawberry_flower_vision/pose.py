"""3D contact point and facing direction of a detected blossom, from its mask and depth.

Conventions (all in the camera optical frame here; the ROS node transforms them):

* ``center``: the contact point, i.e. the blossom centre on the petal plane.
* ``normal``: unit vector out of the blossom face, toward free space. The tool should
  move along ``-normal`` to touch the centre.
* ``standoff``: ``center + standoff_distance * normal``; the pre-contact waypoint.

From a single view the visible surface is always the side facing the camera, so the
estimated normal is oriented toward the camera. When the camera sees a blossom from
behind, this points the wrong way; the evaluator reports that case separately.
"""

from dataclasses import dataclass

import cv2
import numpy as np

from .geometry import backproject, fit_plane_ransac, ray_plane_intersection, valid_depth


@dataclass
class FlowerPose:
    center: np.ndarray          # contact point (m)
    normal: np.ndarray          # unit facing direction, toward the camera side
    diameter: float             # visible blossom diameter (m)
    num_points: int
    inlier_ratio: float
    plane_rms: float            # m
    view_cos: float             # cos(angle between normal and the line of sight)
    quality: float              # 0..1 combined score
    method: str = "plane"


def estimate_flower_pose(mask, depth, intr, near=0.3, far=1.6, depth_tolerance=0.03,
                         plane_threshold=0.004, min_points=15, ransac_iterations=60,
                         min_view_cos=0.2, rng=None, bbox=None):
    """Plane fit on the blossom's depth pixels. Returns FlowerPose or None.

    bbox (x0, y0, x1, y1), if given, limits all image work to that box.
    """
    height, width = mask.shape
    if bbox is None:
        bbox = (0, 0, width, height)
    pad = 4
    x0, y0 = max(0, bbox[0] - pad), max(0, bbox[1] - pad)
    x1, y1 = min(width, bbox[2] + pad), min(height, bbox[3] + pad)
    sub = mask[y0:y1, x0:x1]
    ys, xs = np.nonzero(sub)
    ys, xs = ys + y0, xs + x0
    if len(xs) == 0:
        return None
    z = depth[ys, xs]
    ok = valid_depth(z, near, far)
    ys, xs, z = ys[ok], xs[ok], z[ok]
    if len(z) < min_points:
        return None
    keep = np.abs(z - np.median(z)) < depth_tolerance
    ys, xs, z = ys[keep], xs[keep], z[keep]
    if len(z) < min_points:
        return None
    points = backproject(xs, ys, z, intr)

    fit = fit_plane_ransac(points, threshold=plane_threshold, iterations=ransac_iterations, rng=rng)
    if fit is None:
        return _centroid_only(points, len(xs))
    plane_point, normal, inliers = fit
    if np.dot(normal, -plane_point) < 0:  # face the camera (optical origin)
        normal = -normal

    # Centre: centroid of the filled 2D silhouette (the green centre of the blossom is
    # not white, so the raw mask has a hole there), cast onto the fitted plane.
    filled = _filled_silhouette(sub)
    fy, fx = np.nonzero(filled)
    fy, fx = fy + y0, fx + x0
    ray = np.array([(fx.mean() - intr.cx) / intr.fx, (fy.mean() - intr.cy) / intr.fy, 1.0])
    center = ray_plane_intersection(ray, plane_point, normal, min_cos=0.15)
    method = "plane"
    if center is None or np.linalg.norm(center - plane_point) > 0.05:
        center = points[inliers].mean(axis=0)
        method = "plane_centroid"

    inlier_pts = points[inliers]
    offsets = inlier_pts - center
    radial = np.linalg.norm(offsets - np.outer(offsets @ normal, normal), axis=1)
    diameter = 2.0 * float(np.percentile(radial, 95))
    residual = (inlier_pts - plane_point) @ normal
    rms = float(np.sqrt(np.mean(residual ** 2)))
    view_cos = float(np.dot(normal, -center / np.linalg.norm(center)))
    inlier_ratio = float(inliers.mean())

    # Quality: enough points, mostly planar, not seen edge-on.
    q_points = min(1.0, len(points) / 120.0)
    q_inliers = np.clip((inlier_ratio - 0.4) / 0.5, 0.0, 1.0)
    q_rms = np.clip(1.0 - rms / plane_threshold, 0.0, 1.0)
    q_view = np.clip((view_cos - min_view_cos) / (1.0 - min_view_cos), 0.0, 1.0)
    quality = float(q_points * (0.5 + 0.5 * q_inliers) * (0.6 + 0.4 * q_rms) * (0.3 + 0.7 * q_view))
    return FlowerPose(center=center, normal=normal, diameter=diameter, num_points=len(points),
                      inlier_ratio=inlier_ratio, plane_rms=rms, view_cos=view_cos,
                      quality=quality, method=method)


def _filled_silhouette(mask):
    m = mask.astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    filled = np.zeros_like(m)
    cv2.drawContours(filled, contours, -1, 1, thickness=cv2.FILLED)
    return filled.astype(bool) | mask


def _centroid_only(points, n):
    """Fallback when no plane fits: position only, normal toward the camera."""
    center = np.median(points, axis=0)
    normal = -center / np.linalg.norm(center)
    return FlowerPose(center=center, normal=normal, diameter=0.0, num_points=n,
                      inlier_ratio=0.0, plane_rms=float("nan"), view_cos=1.0,
                      quality=0.1 * min(1.0, n / 120.0), method="centroid")


def approach_clearance(depth, intr, center, normal, length=0.12, radius=0.02,
                       skip=0.012, near=0.3, far=1.6, margin_px=4):
    """Count depth points inside the approach cylinder in front of the blossom.

    The cylinder runs from ``skip`` to ``length`` metres along ``normal`` (the
    blossom's own petals are skipped). Because the normal faces the camera, that
    space is visible in the depth image, so leaves or stalks inside it show up as
    points. Returns the number of blocking points.
    """
    axis = normal / np.linalg.norm(normal)
    # Pixel box covering the cylinder.
    ts = np.linspace(skip, length, 6)
    ortho = np.cross(axis, [1.0, 0.0, 0.0])
    if np.linalg.norm(ortho) < 1e-3:
        ortho = np.cross(axis, [0.0, 1.0, 0.0])
    ortho /= np.linalg.norm(ortho)
    ortho2 = np.cross(axis, ortho)
    samples = [center + t * axis + radius * (a * ortho + b * ortho2)
               for t in ts for a, b in ((1, 0), (-1, 0), (0, 1), (0, -1))]
    samples = np.array(samples)
    samples = samples[samples[:, 2] > 0.05]
    if len(samples) == 0:
        return 0
    us = intr.fx * samples[:, 0] / samples[:, 2] + intr.cx
    vs = intr.fy * samples[:, 1] / samples[:, 2] + intr.cy
    x0 = int(max(0, np.floor(us.min()) - margin_px))
    x1 = int(min(intr.width, np.ceil(us.max()) + margin_px + 1))
    y0 = int(max(0, np.floor(vs.min()) - margin_px))
    y1 = int(min(intr.height, np.ceil(vs.max()) + margin_px + 1))
    if x1 <= x0 or y1 <= y0:
        return 0
    patch = depth[y0:y1, x0:x1]
    ok = valid_depth(patch, near, far)
    ys, xs = np.nonzero(ok)
    if len(xs) == 0:
        return 0
    points = backproject(xs + x0, ys + y0, patch[ys, xs], intr)
    rel = points - center
    t = rel @ axis
    radial = np.linalg.norm(rel - np.outer(t, axis), axis=1)
    return int(np.count_nonzero((t > skip) & (t < length) & (radial < radius)))


def surround_coplanar_fraction(mask, bbox, plane_point, normal, depth, intr, tolerance=0.006, samples=48):
    """Share of depth points just outside the blossom that lie on its fitted plane.

    A real blossom stands in front of leaves and soil, so few surrounding points share
    its plane (Gazebo frames: at most 0.28). Two failure cases score high:
    * white texture on a flat surface (floor, wall): the plane is the surface;
    * a blossom behind a leaf whose transparent texture is ignored by the Gazebo
      Classic depth camera: the "petal" depth is the invisible leaf square, which
      also covers the surroundings (Gazebo frames: 0.31 to 0.52).
    Points are sampled on two circles a few pixels beyond the mask outline.
    Returns NaN when fewer than 12 samples have depth (e.g. a blob cut by the image edge).
    """
    x0, y0, x1, y1 = bbox
    ys, xs = np.nonzero(mask[y0:y1, x0:x1])
    if len(xs) == 0:
        return float("nan")
    xs, ys = xs + x0, ys + y0
    height, width = depth.shape
    cx, cy = xs.mean(), ys.mean()
    reach = np.sqrt((xs - cx) ** 2 + (ys - cy) ** 2).max()
    angles = np.linspace(0, 2 * np.pi, samples, endpoint=False)
    rx = np.concatenate([np.round(cx + r * np.cos(angles)) for r in (reach + 3, reach + 6)]).astype(int)
    ry = np.concatenate([np.round(cy + r * np.sin(angles)) for r in (reach + 3, reach + 6)]).astype(int)
    inside = (rx >= 0) & (rx < width) & (ry >= 0) & (ry < height)
    rx, ry = rx[inside], ry[inside]
    z = depth[ry, rx]
    ok = np.isfinite(z) & (z > 0)
    if ok.sum() < 12:
        return float("nan")
    ring = backproject(rx[ok], ry[ok], z[ok], intr)
    distance = np.abs((ring - plane_point) @ normal)
    return float(np.mean(distance < tolerance))
