"""Unit tests for the ROS-free core. Run with `colcon test` or `python3 -m pytest test/`."""

from pathlib import Path

import cv2
import numpy as np
import pytest

from strawberry_flower_vision.detection import ColorDepthDetector
from strawberry_flower_vision.evaluation import Metrics, greedy_match
from strawberry_flower_vision.geometry import (CameraIntrinsics, angle_between, fit_plane_ransac,
                                               frame_from_normal, matrix_to_quaternion,
                                               matrix_to_rpy, quaternion_to_matrix, rpy_to_matrix)
from strawberry_flower_vision.pipeline import FlowerPipeline
from strawberry_flower_vision.tracking import FlowerTracker, Observation

PACKAGE = Path(__file__).resolve().parents[1]
SIM = PACKAGE.parent / "strawberry_greenhouse_sim"
INTR = CameraIntrinsics.from_fov(640, 480, np.radians(63.0))


def synthetic_flower(center, normal, radius=0.02, background=1.4, hole=0.004):
    """White disk at a known pose in front of a green background, as RGB-D."""
    normal = np.asarray(normal, float) / np.linalg.norm(normal)
    ys, xs = np.mgrid[0:INTR.height, 0:INTR.width]
    rays = np.stack([(xs - INTR.cx) / INTR.fx, (ys - INTR.cy) / INTR.fy, np.ones_like(xs, float)], -1)
    t = (center @ normal) / (rays @ normal)
    hit = rays * t[..., None]
    r = np.linalg.norm(hit - center, axis=-1)
    on_disk = (r <= radius) & (r >= hole) & (t > 0)
    depth = np.full(xs.shape, background, np.float32)
    depth[on_disk] = hit[on_disk][:, 2]
    bgr = np.zeros((INTR.height, INTR.width, 3), np.uint8)
    bgr[:] = (40, 110, 50)
    bgr[on_disk] = (235, 238, 240)
    return bgr, depth


def test_rotation_round_trips():
    rng = np.random.default_rng(0)
    for _ in range(50):
        rpy = rng.uniform(-1.4, 1.4, 3)
        r = rpy_to_matrix(*rpy)
        assert np.allclose(matrix_to_rpy(r), rpy, atol=1e-9)
        assert np.allclose(quaternion_to_matrix(matrix_to_quaternion(r)), r, atol=1e-9)


def test_frame_from_normal_is_right_handed_with_horizontal_x():
    for n in ([0, 0, 1], [0.3, -0.8, 0.4], [1, 0, 0]):
        r = frame_from_normal(n)
        assert np.allclose(r.T @ r, np.eye(3), atol=1e-9)
        assert np.isclose(np.linalg.det(r), 1.0)
        assert np.allclose(r[:, 2], np.asarray(n) / np.linalg.norm(n))
        assert abs(r[2, 0]) < 1e-9  # x axis horizontal


def test_ransac_plane_with_outliers():
    rng = np.random.default_rng(1)
    normal = np.array([0.2, -0.5, 0.84])
    normal /= np.linalg.norm(normal)
    basis = np.linalg.svd(normal[None])[2][1:]
    pts = rng.uniform(-0.02, 0.02, (200, 2)) @ basis + np.array([0.1, 0.0, 0.8])
    pts += 0.0005 * rng.standard_normal(pts.shape)
    outliers = rng.uniform(-0.05, 0.05, (40, 3)) + np.array([0.1, 0.0, 0.85])
    fit = fit_plane_ransac(np.vstack([pts, outliers]), threshold=0.003)
    assert fit is not None
    assert angle_between(fit[1], normal, sign_agnostic=True) < 2.0


@pytest.mark.parametrize("normal", [[0, 0, -1], [0.4, -0.3, -0.87], [0, -0.7, -0.7]])
def test_pipeline_recovers_synthetic_flower(normal):
    center = np.array([0.05, -0.03, 0.85])
    bgr, depth = synthetic_flower(center, normal)
    estimates = FlowerPipeline().process(bgr, depth, INTR)
    assert len(estimates) == 1
    pose = estimates[0].pose
    assert np.linalg.norm(pose.center - center) < 0.004
    expected = np.asarray(normal, float) / np.linalg.norm(normal)
    assert angle_between(pose.normal, expected) < 4.0   # oriented toward the camera
    assert 0.03 < pose.diameter < 0.05


def test_detector_rejects_far_and_large_white_regions():
    bgr, depth = synthetic_flower(np.array([0.0, 0.0, 0.8]), [0, 0, -1])
    bgr[:60] = (230, 235, 230)          # bright wall band at the top
    depth[:60] = 2.5                    # beyond the depth gate
    bgr[400:470, 20:600] = (230, 230, 230)
    depth[400:470, 20:600] = 0.9        # near, but far too large for a blossom
    detections = ColorDepthDetector().detect(bgr, depth, INTR)
    assert len(detections) == 1


def test_white_specks_on_a_flat_floor_are_rejected():
    """Bright specks on a tilted floor plane (like the sand floor) are not flowers."""
    rng = np.random.default_rng(3)
    ys, xs = np.mgrid[0:INTR.height, 0:INTR.width]
    rays = np.stack([(xs - INTR.cx) / INTR.fx, (ys - INTR.cy) / INTR.fy, np.ones_like(xs, float)], -1)
    normal = np.array([0.0, -0.8, -0.6])          # floor seen from above at an angle
    t = 0.7 / (rays @ -normal)
    depth = np.where(t > 0, t, np.nan).astype(np.float32)
    bgr = np.full((INTR.height, INTR.width, 3), (90, 115, 140), np.uint8)
    for _ in range(60):                            # white specks, 2-4 cm at ~1 m
        cx, cy, r = rng.integers(40, 600), rng.integers(200, 470), rng.integers(5, 10)
        cv2.circle(bgr, (int(cx), int(cy)), int(r), (225, 228, 230), -1)
    assert ColorDepthDetector(prefilter_flat_max=1.1).detect(bgr, depth, INTR)  # old behaviour
    assert ColorDepthDetector().detect(bgr, depth, INTR) == []


def test_height_filter():
    from strawberry_flower_vision.pipeline import filter_by_height
    bgr, depth = synthetic_flower(np.array([0.0, 0.0, 0.8]), [0, 0, -1])
    estimates = FlowerPipeline().process(bgr, depth, INTR)
    camera_to_world = np.eye(4)
    camera_to_world[:3, :3] = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]   # optical z -> world y
    camera_to_world[2, 3] = 0.6
    assert len(filter_by_height(estimates, camera_to_world, 0.42, 1.2)) == 1
    camera_to_world[2, 3] = 0.1
    assert filter_by_height(estimates, camera_to_world, 0.42, 1.2) == []


def test_tracker_keeps_ids_and_prunes():
    tracker = FlowerTracker(min_hits=2, max_misses=2)
    a = Observation(np.array([0.0, 1.3, 0.6]), np.array([0, -1.0, 0]), 0.04, 0.9, 0.8)
    b = Observation(np.array([0.2, 1.3, 0.6]), np.array([0, -1.0, 0]), 0.04, 0.9, 0.8)
    for step in range(5):
        jitter = np.array([0.003 * (-1) ** step, 0, 0])
        tracker.update([Observation(a.position + jitter, a.normal, 0.04, 0.9, 0.8), b], float(step))
    ids = sorted(t.id for t in tracker.confirmed())
    assert ids == [1, 2]
    assert np.linalg.norm(tracker.tracks[1].position - a.position) < 0.003
    # b leaves the view (not expected visible): it persists.
    for step in range(5, 10):
        tracker.update([a], float(step), expected_visible=lambda p: p[0] < 0.1)
    assert 2 in tracker.tracks
    # b should be visible but is missing: it is removed after max_misses.
    for step in range(10, 14):
        tracker.update([a], float(step), expected_visible=lambda p: True)
    assert 2 not in tracker.tracks and 1 in tracker.tracks


def test_metrics_counts():
    class Truth:
        def __init__(self, name, pos):
            self.name, self.position, self.normal, self.diameter = name, np.array(pos), None, 0.04

    class Vis:
        def __init__(self, truth):
            self.truth, self.z, self.visible_fraction, self.normal_cam, self.position_cam = truth, 1.0, 1.0, None, None

    truths = [Truth("a", [0, 0, 0]), Truth("b", [1, 0, 0]), Truth("c", [2, 0, 0])]
    m = Metrics(match_gate=0.05)
    preds = [{"position": np.array([0.01, 0, 0])}, {"position": np.array([5, 0, 0])},
             {"position": np.array([2.0, 0.02, 0])}]
    m.add_frame(preds, [Vis(truths[0]), Vis(truths[1])], all_truth=truths)
    s = m.summary()
    assert (s["true_positive"], s["false_positive"], s["false_negative"]) == (1, 1, 1)
    assert s["partially_hidden_detections"] == 1
    assert greedy_match([], [[0, 0, 0]], 0.1) == []


@pytest.mark.skipif(not (SIM / "worlds").exists(), reason="strawberry_greenhouse_sim not next to this package")
def test_mesh_ground_truth_matches_team_labels():
    from strawberry_flower_vision.ground_truth import ground_truth_from_world, read_csv
    dae = SIM / "models" / "textured_strawberry_trial" / "meshes" / "AG06_7.dae"
    flowers = ground_truth_from_world(SIM / "worlds" / "strawberry_greenhouse.world", dae)
    assert len(flowers) == 32
    team = {f.name: f.position for f in read_csv(SIM / "worlds" / "flower_ground_truth.csv")}
    diffs = [np.linalg.norm(f.position - team[f.name]) for f in flowers]
    assert max(diffs) < 0.015   # team points were measured on the visible petal surface
    for f in flowers:
        assert 0.035 < f.diameter < 0.045
        assert np.isclose(np.linalg.norm(f.normal), 1.0)
    upper = [f for f in flowers if f.name.endswith("_1")]
    assert all(f.normal[2] > 0.9 for f in upper)          # upper blossoms face up
    lower_left = [f for f in flowers if f.name.startswith("flower_left") and f.name.endswith("_0")]
    assert all(f.normal[1] < -0.7 for f in lower_left)     # lower left blossoms face the aisle (-y)
