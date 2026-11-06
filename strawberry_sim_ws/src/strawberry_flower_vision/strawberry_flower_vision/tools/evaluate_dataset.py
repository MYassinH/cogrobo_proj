"""Run the perception pipeline on a recorded or rendered dataset and score it.

    python3 -m strawberry_flower_vision.tools.evaluate_dataset --dataset /path/to/dataset
    ros2 run strawberry_flower_vision evaluate_dataset --dataset /path/to/dataset --detector yolo --model best.pt

Ground truth defaults to the mesh-derived CSV of this package. Outputs a JSON
summary and a per-detection CSV next to the dataset (or to --output).
"""

import argparse
import csv
import json
import time
from pathlib import Path

import cv2
from tqdm import tqdm

from strawberry_flower_vision.evaluation import Metrics, visible_ground_truth
from strawberry_flower_vision.geometry import apply_transform, invert_transform, rotate
from strawberry_flower_vision.ground_truth import read_csv
from strawberry_flower_vision.labeling import frame_ids, load_frame
from strawberry_flower_vision.pipeline import DEFAULTS, FlowerPipeline, filter_by_height


def default_ground_truth():
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory("strawberry_flower_vision")) / "data" / "flower_ground_truth_mesh.csv"
    except Exception:
        return Path(__file__).resolve().parents[2] / "data" / "flower_ground_truth_mesh.csv"


def draw(bgr, estimates, visible, intr):
    out = bgr.copy()
    for vis in visible:
        cv2.circle(out, (int(vis.u), int(vis.v)), int(vis.radius_px) + 3, (0, 255, 255), 1)
    for est in estimates:
        x0, y0, x1, y1 = est.detection.bbox
        cv2.rectangle(out, (x0, y0), (x1, y1), (0, 0, 255), 1)
        c = est.pose.center
        tip = c + 0.05 * est.pose.normal
        p0 = (int(intr.fx * c[0] / c[2] + intr.cx), int(intr.fy * c[1] / c[2] + intr.cy))
        p1 = (int(intr.fx * tip[0] / tip[2] + intr.cx), int(intr.fy * tip[1] / tip[2] + intr.cy))
        cv2.arrowedLine(out, p0, p1, (255, 0, 255), 1, tipLength=0.3)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--ground-truth", type=Path, default=default_ground_truth())
    parser.add_argument("--detector", choices=("color", "yolo"), default="color")
    parser.add_argument("--model", default="", help="YOLO weights for --detector yolo")
    parser.add_argument("--far", type=float, default=1.6)
    parser.add_argument("--min-height", type=float, default=DEFAULTS["height"]["min_m"],
                        help="Drop estimates below this world z (m)")
    parser.add_argument("--max-height", type=float, default=DEFAULTS["height"]["max_m"])
    parser.add_argument("--match-gate", type=float, default=0.05, help="metres")
    parser.add_argument("--output", type=Path, default=None)
    parser.add_argument("--overlays", action="store_true", help="Save annotated images")
    args = parser.parse_args(argv)

    out_dir = args.output or args.dataset / "evaluation"
    out_dir.mkdir(parents=True, exist_ok=True)
    flowers = read_csv(args.ground_truth)
    pipeline = FlowerPipeline({"detector": args.detector, "far": args.far,
                               "yolo": {"model_path": args.model}})
    metrics = Metrics(match_gate=args.match_gate)
    ids = frame_ids(args.dataset)
    if not ids:
        raise SystemExit(f"No frames under {args.dataset}/meta")

    for frame_id in tqdm(ids, desc="evaluating"):
        bgr, depth, intr, camera_to_world, _ = load_frame(args.dataset, frame_id)
        world_to_camera = invert_transform(camera_to_world)
        start = time.perf_counter()
        estimates = pipeline.process(bgr, depth, intr)
        estimates = filter_by_height(estimates, camera_to_world, args.min_height, args.max_height)
        latency = time.perf_counter() - start
        predictions = [{
            "position": apply_transform(camera_to_world, e.pose.center)[0],
            "normal": rotate(camera_to_world, e.pose.normal)[0],
            "quality": e.pose.quality, "confidence": e.detection.score,
            "num_points": e.pose.num_points, "blocking_points": e.blocking_points,
            "range_m": float((e.pose.center ** 2).sum() ** 0.5),
        } for e in estimates]
        visible = visible_ground_truth(flowers, world_to_camera, depth, intr, far=args.far)
        metrics.add_frame(predictions, visible, frame_id=frame_id, latency=latency, all_truth=flowers)
        if args.overlays:
            (out_dir / "overlays").mkdir(exist_ok=True)
            cv2.imwrite(str(out_dir / "overlays" / f"{frame_id}.jpg"), draw(bgr, estimates, visible, intr))

    summary = metrics.summary()
    summary.update({"dataset": str(args.dataset), "detector": args.detector,
                    "ground_truth": str(args.ground_truth)})
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    rows = metrics.all_rows()
    if rows:
        keys = sorted({k for row in rows for k in row})
        with (out_dir / "detections.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=keys)
            writer.writeheader()
            writer.writerows(rows)
    print(json.dumps(summary, indent=2))
    print(f"Results in {out_dir}")


if __name__ == "__main__":
    main()
