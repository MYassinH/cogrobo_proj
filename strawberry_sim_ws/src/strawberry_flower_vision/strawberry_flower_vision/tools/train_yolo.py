"""Train a YOLO segmentation model on recorded/rendered flower datasets.

Needs `pip install ultralytics` and preferably a CUDA GPU.

    python3 -m strawberry_flower_vision.tools.train_yolo \
        --datasets ~/flower_dataset/20261021_120000 ~/flower_dataset/20261021_130000 \
        --model yolo11n-seg.pt --epochs 100 --output ~/flower_yolo

Consecutive frames are near-duplicates, so the default split holds out contiguous
blocks of frames (``--split block``) rather than random frames; a random split
overstates validation accuracy. The current world repeats one plant mesh, so even
a block split is optimistic. Report results on a recording from a different part
of the greenhouse or with changed lighting.
"""

import argparse
import os
import shutil
from pathlib import Path

import numpy as np
from tqdm import tqdm

from strawberry_flower_vision.labeling import CLASS_NAMES, frame_ids


def split_frames(ids, val_fraction, mode, rng, block=20):
    ids = list(ids)
    if mode == "random":
        mask = rng.random(len(ids)) < val_fraction
        return [i for i, m in zip(ids, mask) if not m], [i for i, m in zip(ids, mask) if m]
    blocks = [ids[i:i + block] for i in range(0, len(ids), block)]
    n_val = max(1, int(round(val_fraction * len(blocks)))) if len(blocks) > 1 else 0
    val_blocks = set(rng.choice(len(blocks), n_val, replace=False).tolist()) if n_val else set()
    train = [f for b, blk in enumerate(blocks) if b not in val_blocks for f in blk]
    val = [f for b, blk in enumerate(blocks) if b in val_blocks for f in blk]
    return train, val


def link(src, dst, copy):
    if dst.exists() or dst.is_symlink():
        dst.unlink()
    if copy:
        shutil.copy2(src, dst)
    else:
        os.symlink(src.resolve(), dst)


def build_split(datasets, out, val_fraction, mode, seed, copy):
    rng = np.random.default_rng(seed)
    for part in ("train", "val"):
        for sub in ("images", "labels"):
            (out / part / sub).mkdir(parents=True, exist_ok=True)
    counts = {"train": 0, "val": 0}
    for d_index, dataset in enumerate(datasets):
        ids = [i for i in frame_ids(dataset) if (dataset / "labels" / f"{i}.txt").exists()]
        train, val = split_frames(ids, val_fraction, mode, rng)
        for part, part_ids in (("train", train), ("val", val)):
            for frame_id in tqdm(part_ids, desc=f"{dataset.name} {part}"):
                name = f"d{d_index}_{frame_id}"
                link(dataset / "images" / f"{frame_id}.png", out / part / "images" / f"{name}.png", copy)
                link(dataset / "labels" / f"{frame_id}.txt", out / part / "labels" / f"{name}.txt", copy)
                counts[part] += 1
    yaml = out / "data.yaml"
    lines = [f"path: {out.resolve()}", "train: train/images", "val: val/images", "names:"]
    lines += [f"  {i}: {n}" for i, n in enumerate(CLASS_NAMES)]
    yaml.write_text("\n".join(lines) + "\n")
    return yaml, counts


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--datasets", type=Path, nargs="+", required=True)
    parser.add_argument("--output", type=Path, default=Path.home() / "flower_yolo")
    parser.add_argument("--model", default="yolo11n-seg.pt", help="Pretrained weights to start from")
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--device", default="", help="'0' for the first GPU, 'cpu' for CPU")
    parser.add_argument("--val-fraction", type=float, default=0.2)
    parser.add_argument("--split", choices=("block", "random"), default="block")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--copy", action="store_true", help="Copy files instead of symlinking")
    parser.add_argument("--prepare-only", action="store_true")
    args = parser.parse_args(argv)

    yaml, counts = build_split(args.datasets, args.output / "split", args.val_fraction, args.split,
                               args.seed, args.copy)
    print(f"Split written to {yaml}: {counts['train']} train, {counts['val']} val images")
    if args.prepare_only:
        return
    try:
        from ultralytics import YOLO
    except ImportError:
        raise SystemExit("Install Ultralytics first: pip install ultralytics")
    model = YOLO(args.model)
    # Small objects: keep full resolution; flips are fine, large scale changes are not needed.
    model.train(data=str(yaml), epochs=args.epochs, imgsz=args.imgsz, batch=args.batch,
                device=args.device or None, project=str(args.output), name="train",
                fliplr=0.5, scale=0.3, hsv_v=0.4, hsv_s=0.5, mosaic=1.0, close_mosaic=10, seed=args.seed)
    best = Path(model.trainer.best)
    print(f"Best weights: {best}")
    print("Use them with: ros2 launch strawberry_flower_vision flower_vision.launch.py "
          f"detector:=yolo model_path:={best}")


if __name__ == "__main__":
    main()
