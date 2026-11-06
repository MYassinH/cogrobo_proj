"""Automatic YOLO labels from ground truth, plus the on-disk dataset format.

Gazebo Classic has no segmentation camera, so labels are made by projection: each
ground-truth blossom that is visible (see ``evaluation.visible_ground_truth``) is
projected into the image, and its pixels are the white pixels inside the projected
disk whose depth matches the blossom. The result is a polygon per blossom.

Dataset layout (written by the recorder node and the offline renderer):

    <root>/images/<id>.png     colour image (BGR as saved by OpenCV)
    <root>/depth/<id>.png      uint16 depth in millimetres, 0 = no measurement
    <root>/meta/<id>.json      intrinsics, camera pose in the world, stamp
    <root>/labels/<id>.txt     YOLO segmentation labels (class x1 y1 x2 y2 ... normalised)
    <root>/previews/<id>.jpg   optional overlay for checking the labels by eye
"""

import json
from pathlib import Path

import cv2
import numpy as np

from .detection import white_mask
from .evaluation import visible_ground_truth
from .geometry import CameraIntrinsics

CLASS_NAMES = ["open"]          # extend when the world gets buds / wilted flowers


def auto_label(bgr, depth, intr, world_to_camera, flowers, near=0.3, far=1.6,
               min_pixels=10, disk_scale=1.4, class_names=CLASS_NAMES):
    labels = []
    white = white_mask(bgr)
    height, width = depth.shape
    for vis in visible_ground_truth(flowers, world_to_camera, depth, intr, near=near, far=far):
        stage = vis.truth.stage if vis.truth.stage in class_names else class_names[0]
        r = disk_scale * vis.radius_px
        ri = int(np.ceil(r))
        x0, x1 = int(max(0, vis.u - ri)), int(min(width, vis.u + ri + 1))
        y0, y1 = int(max(0, vis.v - ri)), int(min(height, vis.v + ri + 1))
        yy, xx = np.mgrid[y0:y1, x0:x1]
        disk = (xx - vis.u) ** 2 + (yy - vis.v) ** 2 <= r ** 2
        d = depth[y0:y1, x0:x1]
        with np.errstate(invalid="ignore"):
            near_blossom = np.isfinite(d) & (np.abs(d - vis.z) < 0.5 * vis.truth.diameter + 0.01)
        local = disk & near_blossom & white[y0:y1, x0:x1]
        if local.sum() < min_pixels:
            continue
        mask = np.zeros((height, width), np.uint8)
        mask[y0:y1, x0:x1] = local
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            continue
        hull = cv2.convexHull(np.concatenate(contours)).reshape(-1, 2)
        if len(hull) < 3:
            continue
        xs, ys = hull[:, 0], hull[:, 1]
        labels.append({
            "name": vis.truth.name,
            "class_id": class_names.index(stage),
            "polygon": hull.astype(float),
            "bbox": (int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1),
            "pixels": int(local.sum()),
            "visible_fraction": vis.visible_fraction,
            "range_m": vis.z,
        })
    return labels


def yolo_lines(labels, width, height):
    lines = []
    for lab in labels:
        coords = []
        for x, y in lab["polygon"]:
            coords += [f"{np.clip(x / width, 0, 1):.5f}", f"{np.clip(y / height, 0, 1):.5f}"]
        lines.append(" ".join([str(lab["class_id"])] + coords))
    return lines


def draw_labels(bgr, labels, color=(0, 0, 255)):
    out = bgr.copy()
    for lab in labels:
        cv2.polylines(out, [lab["polygon"].astype(np.int32)], True, color, 1)
        x0, y0, _, _ = lab["bbox"]
        cv2.putText(out, lab["name"].replace("flower_", ""), (x0, max(10, y0 - 3)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, color, 1, cv2.LINE_AA)
    return out


# ----------------------------------------------------------------------------- dataset I/O

def save_frame(root, frame_id, bgr, depth, intr, camera_to_world, labels=None, stamp=0.0,
               extra=None, preview=True):
    root = Path(root)
    for sub in ("images", "depth", "meta", "labels", "previews"):
        (root / sub).mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(root / "images" / f"{frame_id}.png"), bgr)
    depth_mm = np.where(np.isfinite(depth), np.clip(depth * 1000.0, 0, 65535), 0).astype(np.uint16)
    cv2.imwrite(str(root / "depth" / f"{frame_id}.png"), depth_mm)
    meta = {"stamp": stamp, "intrinsics": intr.to_dict(),
            "T_world_camera": np.asarray(camera_to_world).tolist()}
    meta.update(extra or {})
    (root / "meta" / f"{frame_id}.json").write_text(json.dumps(meta, indent=1))
    if labels is not None:
        height, width = depth.shape
        (root / "labels" / f"{frame_id}.txt").write_text("\n".join(yolo_lines(labels, width, height)))
        if preview:
            cv2.imwrite(str(root / "previews" / f"{frame_id}.jpg"), draw_labels(bgr, labels))


def load_frame(root, frame_id):
    root = Path(root)
    bgr = cv2.imread(str(root / "images" / f"{frame_id}.png"), cv2.IMREAD_COLOR)
    depth_mm = cv2.imread(str(root / "depth" / f"{frame_id}.png"), cv2.IMREAD_UNCHANGED)
    depth = depth_mm.astype(np.float32) / 1000.0
    depth[depth_mm == 0] = np.nan
    meta = json.loads((root / "meta" / f"{frame_id}.json").read_text())
    intr = CameraIntrinsics.from_dict(meta["intrinsics"])
    return bgr, depth, intr, np.array(meta["T_world_camera"]), meta


def frame_ids(root):
    return sorted(p.stem for p in (Path(root) / "meta").glob("*.json"))


def write_dataset_yaml(root, class_names=CLASS_NAMES):
    root = Path(root)
    lines = [f"path: {root.resolve()}", "train: images", "val: images", "names:"]
    lines += [f"  {i}: {name}" for i, name in enumerate(class_names)]
    (root / "dataset.yaml").write_text("\n".join(lines) + "\n")
