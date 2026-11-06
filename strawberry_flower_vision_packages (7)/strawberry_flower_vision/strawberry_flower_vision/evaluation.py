"""Ground-truth visibility, matching and error metrics for flower detection and pose."""

from dataclasses import dataclass

import numpy as np

from .geometry import angle_between, apply_transform, project, rotate


@dataclass
class VisibleFlower:
    truth: object               # ground_truth.FlowerTruth
    u: float
    v: float
    z: float                    # depth of the centre along the optical axis (m)
    radius_px: float
    visible_fraction: float     # share of the blossom disk whose depth matches the blossom
    position_cam: np.ndarray
    normal_cam: np.ndarray = None


def visible_ground_truth(flowers, world_to_camera, depth, intr, near=0.3, far=1.6,
                         min_visible_fraction=0.25, border_px=2):
    """Ground-truth flowers that should be detectable in this image.

    A flower counts as visible if its centre projects inside the image, lies within
    [near, far], and enough of its disk shows a depth close to the blossom's depth
    (so it is not hidden behind a leaf).
    """
    result = []
    if not flowers:
        return result
    positions = np.array([f.position for f in flowers])
    cam = apply_transform(world_to_camera, positions)
    us, vs, zs = project(cam, intr)
    for f, p, u, v, z in zip(flowers, cam, us, vs, zs):
        if not np.isfinite(u) or not (near <= z <= far):
            continue
        if not (border_px <= u < intr.width - border_px and border_px <= v < intr.height - border_px):
            continue
        radius_px = max(1.5, 0.5 * f.diameter * intr.fx / z)
        r = int(np.ceil(radius_px))
        x0, x1 = int(max(0, u - r)), int(min(intr.width, u + r + 1))
        y0, y1 = int(max(0, v - r)), int(min(intr.height, v + r + 1))
        yy, xx = np.mgrid[y0:y1, x0:x1]
        disk = (xx - u) ** 2 + (yy - v) ** 2 <= radius_px ** 2
        d = depth[y0:y1, x0:x1][disk]
        tolerance = 0.5 * f.diameter + 0.015
        with np.errstate(invalid="ignore"):
            match = np.isfinite(d) & (np.abs(d - z) < tolerance)
        fraction = float(match.mean()) if d.size else 0.0
        if fraction < min_visible_fraction:
            continue
        normal_cam = rotate(world_to_camera, f.normal)[0] if f.normal is not None else None
        result.append(VisibleFlower(f, float(u), float(v), float(z), float(radius_px), fraction,
                                    p, normal_cam))
    return result


def greedy_match(predicted, truth, gate):
    """predicted: (N,3), truth: (M,3) -> list of (i, j, distance), nearest first."""
    if len(predicted) == 0 or len(truth) == 0:
        return []
    dist = np.linalg.norm(np.asarray(predicted)[:, None, :] - np.asarray(truth)[None, :, :], axis=2)
    pairs, used_p, used_t = [], set(), set()
    for flat in np.argsort(dist, axis=None):
        i, j = np.unravel_index(flat, dist.shape)
        if dist[i, j] > gate:
            break
        if i in used_p or j in used_t:
            continue
        used_p.add(i)
        used_t.add(j)
        pairs.append((int(i), int(j), float(dist[i, j])))
    return pairs


class Metrics:
    """Accumulates per-frame matches and reports detection and pose errors."""

    def __init__(self, match_gate=0.05):
        self.match_gate = match_gate
        self.rows = []          # one row per matched detection
        self.true_positive = 0
        self.false_positive = 0
        self.false_negative = 0
        self.partially_hidden = 0   # detections of real flowers the visibility test called hidden
        self.miss_rows = []         # one row per false positive or missed flower, for diagnosis
        self.by_context = {}        # e.g. {"static": [tp, fp, fn], "moving": [...]}
        self.frames = 0
        self.latencies = []

    def add_frame(self, predictions, visible, frame_id="", latency=None, all_truth=None, context=None):
        """predictions: list of dicts with 'position', 'normal' (world frame) and optional extras.
        visible: list of VisibleFlower (truth in world frame).
        all_truth: optional list of every FlowerTruth. A detection that matches no visible
        flower but does match a real one (mostly hidden, or seen edge-on) is counted as
        `partially_hidden` instead of a false positive.
        context: optional dict copied into every row; context["state"] (e.g. "static" or
        "moving") also splits precision and recall in the summary."""
        context = dict(context or {})
        self.frames += 1
        if latency is not None:
            self.latencies.append(latency)
        pred_pos = [p["position"] for p in predictions]
        truth_pos = [v.truth.position for v in visible]
        pairs = greedy_match(pred_pos, truth_pos, self.match_gate)
        self.true_positive += len(pairs)
        unmatched = [i for i in range(len(predictions)) if i not in {p[0] for p in pairs}]
        hidden = 0
        hidden_ids = set()
        if all_truth and unmatched:
            visible_names = {v.truth.name for v in visible}
            others = [f for f in all_truth if f.name not in visible_names]
            extra = greedy_match([predictions[i]["position"] for i in unmatched],
                                 [f.position for f in others], self.match_gate)
            hidden = len(extra)
            hidden_ids = {unmatched[a] for a, _, _ in extra}
        self.partially_hidden += hidden
        fp = len(predictions) - len(pairs) - hidden
        fn = len(visible) - len(pairs)
        self.false_positive += fp
        self.false_negative += fn
        if "state" in context:
            counts = self.by_context.setdefault(context["state"], [0, 0, 0])
            counts[0] += len(pairs)
            counts[1] += fp
            counts[2] += fn
        matched_truth = {j for _, j, _ in pairs}
        truth_all = all_truth or [v.truth for v in visible]
        for i in unmatched:
            if i in hidden_ids:
                continue
            pos = predictions[i]["position"]
            d = [np.linalg.norm(pos - f.position) for f in truth_all]
            k = int(np.argmin(d)) if d else -1
            row = {"type": "false_positive", "frame": frame_id,
                   "x": float(pos[0]), "y": float(pos[1]), "z": float(pos[2]),
                   "nearest_flower": truth_all[k].name if k >= 0 else "",
                   "nearest_distance_m": float(d[k]) if k >= 0 else float("nan")}
            for key in ("quality", "confidence", "num_points", "range_m"):
                if key in predictions[i]:
                    row[key] = predictions[i][key]
            row.update(context)
            self.miss_rows.append(row)
        for j, vis in enumerate(visible):
            if j in matched_truth:
                continue
            d = [np.linalg.norm(p["position"] - vis.truth.position) for p in predictions]
            row = {"type": "missed", "frame": frame_id, "flower": vis.truth.name, "range_m": vis.z,
                   "visible_fraction": vis.visible_fraction,
                   "nearest_distance_m": float(min(d)) if d else float("nan")}
            row.update(context)
            self.miss_rows.append(row)
        for i, j, dist in pairs:
            pred, vis = predictions[i], visible[j]
            row = {
                "type": "match",
                "frame": frame_id,
                "flower": vis.truth.name,
                "range_m": vis.z,
                "visible_fraction": vis.visible_fraction,
                "position_error_m": dist,
                "error_x": float(pred["position"][0] - vis.truth.position[0]),
                "error_y": float(pred["position"][1] - vis.truth.position[1]),
                "error_z": float(pred["position"][2] - vis.truth.position[2]),
            }
            if vis.truth.normal is not None and pred.get("normal") is not None:
                row["normal_error_deg"] = angle_between(pred["normal"], vis.truth.normal)
                row["axis_error_deg"] = angle_between(pred["normal"], vis.truth.normal, sign_agnostic=True)
                # Was the true face pointing away from the camera (seen from behind)?
                if vis.normal_cam is not None:
                    row["seen_from_behind"] = bool(np.dot(vis.normal_cam, -vis.position_cam) < 0)
            for key in ("quality", "confidence", "num_points", "blocking_points"):
                if key in pred:
                    row[key] = pred[key]
            row.update(context)
            self.rows.append(row)
        return pairs

    def all_rows(self):
        """Matches, false positives and misses, for one CSV file."""
        return self.rows + self.miss_rows

    def summary(self):
        tp, fp, fn = self.true_positive, self.false_positive, self.false_negative
        out = {
            "frames": self.frames,
            "true_positive": tp, "false_positive": fp, "false_negative": fn,
            "partially_hidden_detections": self.partially_hidden,
            "precision": tp / (tp + fp) if tp + fp else float("nan"),
            "recall": tp / (tp + fn) if tp + fn else float("nan"),
        }
        for state, (s_tp, s_fp, s_fn) in sorted(self.by_context.items()):
            out[f"when_{state}"] = {
                "true_positive": s_tp, "false_positive": s_fp, "false_negative": s_fn,
                "precision": s_tp / (s_tp + s_fp) if s_tp + s_fp else float("nan"),
                "recall": s_tp / (s_tp + s_fn) if s_tp + s_fn else float("nan"),
            }
        if self.rows:
            pos = np.array([r["position_error_m"] for r in self.rows]) * 1000
            out.update({
                "position_error_mm_mean": float(pos.mean()),
                "position_error_mm_median": float(np.median(pos)),
                "position_error_mm_p95": float(np.percentile(pos, 95)),
            })
            normal_rows = [r for r in self.rows if "normal_error_deg" in r]
            if normal_rows:
                front = [r for r in normal_rows if not r.get("seen_from_behind", False)]
                ang = np.array([r["normal_error_deg"] for r in normal_rows])
                axis = np.array([r["axis_error_deg"] for r in normal_rows])
                out.update({
                    "normal_error_deg_median": float(np.median(ang)),
                    "normal_error_deg_p95": float(np.percentile(ang, 95)),
                    "axis_error_deg_median": float(np.median(axis)),
                    "axis_error_deg_p95": float(np.percentile(axis, 95)),
                    "share_seen_from_behind": float(np.mean([r.get("seen_from_behind", False)
                                                            for r in normal_rows])),
                })
                if front:
                    f_ang = np.array([r["normal_error_deg"] for r in front])
                    out["normal_error_deg_median_front_views"] = float(np.median(f_ang))
            ranges = np.array([r["range_m"] for r in self.rows])
            bins = [(0.3, 0.6), (0.6, 0.9), (0.9, 1.2), (1.2, 1.6)]
            by_range = {}
            for lo, hi in bins:
                sel = (ranges >= lo) & (ranges < hi)
                if sel.any():
                    by_range[f"{lo:.1f}-{hi:.1f} m"] = {
                        "n": int(sel.sum()),
                        "position_error_mm_median": float(np.median(pos[sel])),
                    }
            out["by_range"] = by_range
        if self.latencies:
            lat = np.array(self.latencies) * 1000
            out["latency_ms_mean"] = float(lat.mean())
            out["latency_ms_p95"] = float(np.percentile(lat, 95))
        return out
