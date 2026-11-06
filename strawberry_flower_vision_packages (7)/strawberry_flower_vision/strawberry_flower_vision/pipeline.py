"""Detector + pose estimator + approach clearance, shared by the ROS node and offline tools."""

import copy
from dataclasses import dataclass

import numpy as np

from .detection import ColorDepthDetector, Detection, YoloDetector
from .pose import FlowerPose, approach_clearance, estimate_flower_pose, surround_coplanar_fraction

DEFAULTS = {
    "detector": "color",            # "color" or "yolo"
    "near": 0.45,                   # closer than this is TIAGo's own arm (seen at ~0.34 m);
                                    # flowers in recorded Gazebo frames were >= 0.66 m away
    "far": 1.6,                     # ignore anything farther (walls, the other bed)
    "color": {
        "s_max": 70, "v_min": 110, "rgb_spread_max": 60, "min_pixels": 12,
        "depth_tolerance": 0.03, "min_diameter": 0.012, "max_diameter": 0.08,
        "max_aspect": 4.0, "merge_distance": 0.03, "expected_diameter": 0.04,
        "prefilter_flat_max": 0.85, "coplanar_tolerance": 0.006,
    },
    # Checks on every detection, whatever the detector (tuned on recorded Gazebo frames).
    "checks": {
        "max_surround_coplanar": 0.30,  # correct blossoms <= 0.28; leaf-depth errors >= 0.31
        "coplanar_tolerance": 0.006,
        "border_margin_px": 2,          # blobs this close to the image edge need ring evidence (see below)
    },
    "yolo": {
        "model_path": "", "confidence": 0.35, "device": "", "image_size": 640,
    },
    "pose": {
        "depth_tolerance": 0.03, "plane_threshold": 0.004, "min_points": 15,
        "ransac_iterations": 60, "min_quality": 0.05,
    },
    "clearance": {
        "length": 0.12, "radius": 0.02, "skip": 0.012,
    },
    "standoff_distance": 0.10,
    # Height limits in the world frame (z up). Flowers in this greenhouse sit 0.54 to
    # 0.69 m above the floor; the bed top is at 0.37 m. Applied where the camera pose
    # in the world is known (ROS node, offline evaluation).
    "height": {"min_m": 0.42, "max_m": 1.2},
}


def merged_config(overrides=None):
    config = copy.deepcopy(DEFAULTS)
    for key, value in (overrides or {}).items():
        if isinstance(value, dict) and isinstance(config.get(key), dict):
            config[key].update(value)
        else:
            config[key] = value
    return config


@dataclass
class FlowerEstimate:
    detection: Detection
    pose: FlowerPose
    blocking_points: int

    @property
    def standoff(self):
        return self.pose.center + self._standoff_distance * self.pose.normal

    _standoff_distance: float = 0.10


def filter_by_height(estimates, camera_to_world, min_m, max_m):
    """Keep estimates whose contact point lies between min_m and max_m (world z)."""
    keep = []
    for est in estimates:
        z = camera_to_world[:3, :3][2] @ est.pose.center + camera_to_world[2, 3]
        if min_m <= z <= max_m:
            keep.append(est)
    return keep


class FlowerPipeline:
    def __init__(self, config=None):
        self.config = merged_config(config)
        c = self.config
        if c["detector"] == "yolo":
            y = c["yolo"]
            if not y["model_path"]:
                raise ValueError("detector=yolo needs yolo.model_path")
            self.detector = YoloDetector(y["model_path"], confidence=y["confidence"],
                                         device=y["device"] or None, image_size=y["image_size"],
                                         near=c["near"], far=c["far"])
        else:
            self.detector = ColorDepthDetector(near=c["near"], far=c["far"], **c["color"])
        self.rng = np.random.default_rng(0)

    def process(self, bgr, depth, intr):
        """Returns a list of FlowerEstimate in the camera optical frame."""
        c = self.config
        p = c["pose"]
        estimates = []
        k = c["checks"]
        margin = k["border_margin_px"]
        for det in self.detector.detect(bgr, depth, intr):
            x0, y0, x1, y1 = det.bbox
            at_border = margin >= 0 and (x0 < margin or y0 < margin or x1 > intr.width - margin
                                         or y1 > intr.height - margin)
            pose = estimate_flower_pose(
                det.mask, depth, intr, near=c["near"], far=c["far"],
                depth_tolerance=p["depth_tolerance"], plane_threshold=p["plane_threshold"],
                min_points=p["min_points"], ransac_iterations=p["ransac_iterations"], rng=self.rng,
                bbox=det.bbox)
            if pose is None or pose.quality < p["min_quality"]:
                continue
            coplanar = surround_coplanar_fraction(det.mask, det.bbox, pose.center, pose.normal, depth, intr,
                                                  tolerance=k["coplanar_tolerance"])
            det.info["surround_coplanar"] = coplanar
            if np.isnan(coplanar):
                # No surroundings to compare with: trust it only if it is not cut by the edge
                # (walls and bed rims at the image edge were the false positives here).
                if at_border:
                    continue
            elif coplanar > k["max_surround_coplanar"]:
                continue
            blocking = approach_clearance(depth, intr, pose.center, pose.normal,
                                          near=c["near"], far=c["far"], **c["clearance"])
            estimates.append(FlowerEstimate(det, pose, blocking,
                                            _standoff_distance=c["standoff_distance"]))
        return estimates
