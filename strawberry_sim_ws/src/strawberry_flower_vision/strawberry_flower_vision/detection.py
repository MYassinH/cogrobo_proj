"""2D flower detectors. Pure NumPy/OpenCV; the YOLO backend imports Ultralytics lazily.

Two backends share one output type (``Detection``):

* ``ColorDepthDetector``: white, unsaturated pixels inside a depth window, grouped
  into blobs and kept only if their metric size matches a strawberry blossom. Works
  in the current greenhouse with no training. It is the baseline and the
  auto-labeller's helper.
* ``YoloDetector``: a YOLO segmentation (or box) model trained on images recorded
  from the simulation. Needed once the scene has buds, other white objects, or
  lighting changes that break the colour rule.
"""

from dataclasses import dataclass, field

import cv2
import numpy as np

from .geometry import backproject, valid_depth


@dataclass
class Detection:
    mask: np.ndarray            # bool HxW, full image size
    bbox: tuple                 # (x0, y0, x1, y1) pixel box, inclusive-exclusive
    score: float                # 0..1
    label: str = "open"
    source: str = "color"
    info: dict = field(default_factory=dict)

    @property
    def center_px(self):
        ys, xs = np.nonzero(self.mask)
        return float(xs.mean()), float(ys.mean())


def _bbox(mask):
    ys, xs = np.nonzero(mask)
    return int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1


def white_mask(bgr, s_max=70, v_min=110, rgb_spread_max=60):
    """Bright, low-saturation pixels. Petals in the sim are white to blue-grey when shaded."""
    b, g, r = cv2.split(bgr)
    hi = cv2.max(cv2.max(b, g), r)
    lo = cv2.min(cv2.min(b, g), r)
    spread = cv2.subtract(hi, lo)
    # HSV saturation = spread / max (scaled to 0..255), value = max.
    sat = cv2.divide(spread, hi, scale=255)
    return (sat <= s_max) & (hi >= v_min) & (spread <= rgb_spread_max)


def metric_extent(points):
    """Major and minor extents (m) of a roughly planar blob, from robust percentiles."""
    centered = points - np.median(points, axis=0)
    _, _, vt = np.linalg.svd(centered, full_matrices=False)
    proj = centered @ vt[:2].T
    lo = np.percentile(proj, 3, axis=0)
    hi = np.percentile(proj, 97, axis=0)
    major, minor = sorted(hi - lo, reverse=True)
    return float(major), float(minor)


class ColorDepthDetector:
    """White-blob detector gated by depth and by metric blossom size."""

    def __init__(self, s_max=70, v_min=110, rgb_spread_max=60, near=0.3, far=1.6,
                 min_pixels=12, depth_tolerance=0.03, min_diameter=0.012,
                 max_diameter=0.08, max_aspect=4.0, merge_distance=0.03,
                 expected_diameter=0.04, close_kernel=3, prefilter_flat_max=0.85,
                 coplanar_tolerance=0.006):
        self.s_max = s_max
        self.v_min = v_min
        self.rgb_spread_max = rgb_spread_max
        self.near = near
        self.far = far
        self.min_pixels = min_pixels
        self.depth_tolerance = depth_tolerance
        self.min_diameter = min_diameter
        self.max_diameter = max_diameter
        self.max_aspect = max_aspect
        self.merge_distance = merge_distance
        self.expected_diameter = expected_diameter
        self.close_kernel = close_kernel
        # A blossom stands out from what is behind it. A white patch of floor or wall
        # texture lies in the same plane as the pixels around it, so it is rejected.
        self.prefilter_flat_max = prefilter_flat_max
        self.coplanar_tolerance = coplanar_tolerance

    def candidate_mask(self, bgr, depth):
        mask = white_mask(bgr, self.s_max, self.v_min, self.rgb_spread_max)
        if depth is not None:
            mask &= valid_depth(depth, self.near, self.far)
        mask = mask.astype(np.uint8)
        if self.close_kernel > 1:
            kernel = np.ones((self.close_kernel, self.close_kernel), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        return mask

    def detect(self, bgr, depth, intr):
        """bgr: HxWx3 uint8; depth: HxW float metres (NaN/inf allowed); intr: CameraIntrinsics."""
        raw = self.candidate_mask(bgr, depth)
        count, labels, stats, centroids = cv2.connectedComponentsWithStats(raw, connectivity=8)
        flat = self.flat_components(labels, stats, centroids, depth, count)
        blobs = []
        for label in range(1, count):
            if stats[label, cv2.CC_STAT_AREA] < self.min_pixels or flat[label]:
                continue
            x, y, w, h = stats[label, :4]
            ys, xs = np.nonzero(labels[y:y + h, x:x + w] == label)
            ys, xs = ys + y, xs + x
            z = depth[ys, xs]
            ok = valid_depth(z, self.near, self.far)
            if ok.sum() < self.min_pixels:
                continue
            ys, xs, z = ys[ok], xs[ok], z[ok]
            keep = np.abs(z - np.median(z)) < self.depth_tolerance
            ys, xs, z = ys[keep], xs[keep], z[keep]
            if len(z) < self.min_pixels:
                continue
            points = backproject(xs, ys, z, intr)
            blobs.append({"xs": xs, "ys": ys, "points": points,
                          "center": np.median(points, axis=0)})

        blobs = self._merge(blobs)
        detections = []
        height, width = depth.shape
        for blob in blobs:
            major, minor = metric_extent(blob["points"]) if len(blob["points"]) >= 5 else (0.0, 0.0)
            # Partially hidden blossoms can look small, so test the larger extent.
            if not self.min_diameter <= major <= self.max_diameter:
                continue
            if minor > 0 and major / max(minor, 1e-4) > self.max_aspect:
                continue
            mask = np.zeros((height, width), bool)
            mask[blob["ys"], blob["xs"]] = True
            size_score = float(np.exp(-((major - self.expected_diameter) / 0.02) ** 2))
            fill_score = min(1.0, len(blob["xs"]) / 40.0)
            detections.append(Detection(
                mask=mask, bbox=_bbox(mask), score=0.5 + 0.5 * size_score * fill_score,
                label="open", source="color",
                info={"diameter_2d": major, "pixels": int(len(blob["xs"]))}))
        return detections

    def flat_components(self, labels, stats, centroids, depth, count, pairs=16):
        """Vectorised first pass: True for components lying flat in their surroundings.

        For any plane, 1/depth is an affine function of the pixel coordinates. So on a
        flat surface the mean of 1/depth at two opposite points around a blob equals
        1/depth at the blob's pixel centroid, which is the mean of 1/depth over the
        blob. Floor and wall specks pass this test; a blossom in front of leaves and
        soil does not. A stricter test on the fitted petal plane runs in the pipeline
        (pose.surround_coplanar_fraction).
        """
        flat = np.zeros(count, bool)
        if count <= 1 or self.prefilter_flat_max >= 1.0:
            return flat
        height, width = depth.shape
        valid = np.isfinite(depth) & (depth > 0)
        inv = np.where(valid, 1.0 / np.where(valid, depth, 1.0), 0.0)
        lab = labels.ravel()
        inv_sum = np.bincount(lab, weights=inv.ravel(), minlength=count)
        n_valid = np.bincount(lab, weights=valid.ravel().astype(float), minlength=count)
        ids = np.nonzero((stats[:, cv2.CC_STAT_AREA] >= self.min_pixels) & (n_valid > 0))[0]
        ids = ids[ids > 0]
        if len(ids) == 0:
            return flat
        center_inv = inv_sum[ids] / n_valid[ids]
        cx, cy = centroids[ids, 0], centroids[ids, 1]
        radius = 0.5 * np.maximum(stats[ids, cv2.CC_STAT_WIDTH], stats[ids, cv2.CC_STAT_HEIGHT]) + 3
        angles = np.linspace(0, np.pi, pairs, endpoint=False)
        scores = []
        for extra in (0.0, 3.0):
            r = (radius + extra)[:, None]
            ax = np.round(cx[:, None] + r * np.cos(angles)).astype(int)
            ay = np.round(cy[:, None] + r * np.sin(angles)).astype(int)
            bx = np.round(cx[:, None] - r * np.cos(angles)).astype(int)
            by = np.round(cy[:, None] - r * np.sin(angles)).astype(int)
            ok = ((ax >= 0) & (ax < width) & (ay >= 0) & (ay < height) &
                  (bx >= 0) & (bx < width) & (by >= 0) & (by < height))
            axc, ayc = np.clip(ax, 0, width - 1), np.clip(ay, 0, height - 1)
            bxc, byc = np.clip(bx, 0, width - 1), np.clip(by, 0, height - 1)
            ok &= valid[ayc, axc] & valid[byc, bxc]
            mid = 0.5 * (inv[ayc, axc] + inv[byc, bxc])
            # Tolerance in depth units: d(1/z) = dz / z^2.
            tol = self.coplanar_tolerance * center_inv[:, None] ** 2
            scores.append(np.where(ok, np.abs(mid - center_inv[:, None]) < tol, np.nan))
        scores = np.concatenate(scores, axis=1)
        counted = np.isfinite(scores)
        enough = counted.sum(axis=1) >= 8
        fraction = np.where(counted, scores, 0.0).sum(axis=1) / np.maximum(counted.sum(axis=1), 1)
        flat[ids] = enough & (fraction > self.prefilter_flat_max)
        return flat

    def _merge(self, blobs):
        """Join blobs of one blossom that a sepal or stalk split in the image.

        Connected components over the blob centres (within merge_distance), computed
        with one distance matrix so that thousands of small specks stay fast.
        """
        n = len(blobs)
        if n < 2:
            return blobs
        centers = np.array([b["center"] for b in blobs])
        near = np.zeros((n, n), bool)
        for start in range(0, n, 512):   # chunked to bound memory
            block = centers[start:start + 512]
            near[start:start + 512] = np.linalg.norm(block[:, None] - centers[None], axis=2) < self.merge_distance
        group = -np.ones(n, int)
        current = 0
        for seed in range(n):
            if group[seed] >= 0:
                continue
            group[seed] = current
            stack = [seed]
            while stack:
                i = stack.pop()
                members = np.nonzero(near[i] & (group < 0))[0]
                group[members] = current
                stack.extend(members.tolist())
            current += 1
        merged = []
        for g in range(current):
            parts = [blobs[i] for i in np.nonzero(group == g)[0]]
            if len(parts) == 1:
                merged.append(parts[0])
                continue
            joined = {k: np.concatenate([b[k] for b in parts]) for k in ("xs", "ys", "points")}
            joined["center"] = np.median(joined["points"], axis=0)
            merged.append(joined)
        return merged


class YoloDetector:
    """Ultralytics YOLO (segmentation or detection) wrapper.

    For a box-only model, the mask inside each box is the white-pixel mask; the
    pose estimator needs petal pixels, not the whole box.
    """

    def __init__(self, model_path, confidence=0.35, device=None, image_size=640,
                 near=0.3, far=1.6, label_map=None):
        try:
            from ultralytics import YOLO
        except ImportError as error:
            raise ImportError("YOLO backend needs `pip install ultralytics`") from error
        self.model = YOLO(model_path)
        self.confidence = confidence
        self.device = device
        self.image_size = image_size
        self.near = near
        self.far = far
        self.label_map = label_map or {}

    def detect(self, bgr, depth, intr):
        result = self.model.predict(bgr, conf=self.confidence, imgsz=self.image_size,
                                    device=self.device, verbose=False)[0]
        height, width = bgr.shape[:2]
        depth_ok = valid_depth(depth, self.near, self.far) if depth is not None else np.ones((height, width), bool)
        detections = []
        if result.boxes is None:
            return detections
        boxes = result.boxes.xyxy.cpu().numpy()
        scores = result.boxes.conf.cpu().numpy()
        classes = result.boxes.cls.cpu().numpy().astype(int)
        masks = None
        if getattr(result, "masks", None) is not None:
            masks = result.masks.data.cpu().numpy()
            if masks.shape[1:] != (height, width):
                masks = np.stack([cv2.resize(m, (width, height), interpolation=cv2.INTER_NEAREST)
                                  for m in masks])
        white = white_mask(bgr)
        for i, (box, score, cls) in enumerate(zip(boxes, scores, classes)):
            x0, y0, x1, y1 = [int(round(v)) for v in box]
            x0, y0 = max(x0, 0), max(y0, 0)
            x1, y1 = min(x1, width), min(y1, height)
            if x1 <= x0 or y1 <= y0:
                continue
            if masks is not None:
                mask = masks[i] > 0.5
            else:
                mask = np.zeros((height, width), bool)
                mask[y0:y1, x0:x1] = white[y0:y1, x0:x1]
                if mask.sum() < 5:
                    mask[y0:y1, x0:x1] = True
            mask &= depth_ok
            if mask.sum() < 5:
                continue
            name = self.model.names.get(int(cls), str(cls)) if hasattr(self.model, "names") else str(cls)
            detections.append(Detection(mask=mask, bbox=(x0, y0, x1, y1), score=float(score),
                                        label=self.label_map.get(name, name), source="yolo"))
        return detections
