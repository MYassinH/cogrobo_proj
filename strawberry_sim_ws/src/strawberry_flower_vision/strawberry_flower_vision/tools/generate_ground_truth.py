"""Write mesh-derived flower ground truth (position, facing direction, diameter).

Usage (no ROS needed):
    python3 -m strawberry_flower_vision.tools.generate_ground_truth \
        --world  ../strawberry_greenhouse_sim/worlds/strawberry_greenhouse.world \
        --mesh   ../strawberry_greenhouse_sim/models/textured_strawberry_trial/meshes/AG06_7.dae \
        --output data/flower_ground_truth_mesh.csv
or, after building:  ros2 run strawberry_flower_vision generate_ground_truth
"""

import argparse
from pathlib import Path

import numpy as np

from strawberry_flower_vision.ground_truth import (blossoms_from_mesh, ground_truth_from_world,
                                                   load_dae, read_csv, write_csv)


def default_paths():
    try:
        from ament_index_python.packages import get_package_share_directory
        sim = Path(get_package_share_directory("strawberry_greenhouse_sim"))
        own = Path(get_package_share_directory("strawberry_flower_vision"))
    except Exception:  # running from source without ROS
        own = Path(__file__).resolve().parents[2]
        sim = own.parent / "strawberry_greenhouse_sim"
    return (sim / "worlds" / "strawberry_greenhouse.world",
            sim / "models" / "textured_strawberry_trial" / "meshes" / "AG06_7.dae",
            sim / "worlds" / "flower_ground_truth.csv",
            own / "data" / "flower_ground_truth_mesh.csv")


def main(argv=None):
    world, mesh, team_csv, output = default_paths()
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--world", type=Path, default=world)
    parser.add_argument("--mesh", type=Path, default=mesh)
    parser.add_argument("--compare", type=Path, default=team_csv,
                        help="Existing CSV to compare positions with")
    parser.add_argument("--output", type=Path, default=output)
    args = parser.parse_args(argv)

    for i, b in enumerate(blossoms_from_mesh(load_dae(args.mesh))):
        print(f"mesh blossom {i}: centre {np.round(b.center, 4)} m, "
              f"facing {np.round(b.normal, 3)}, diameter {b.diameter * 100:.1f} cm")
    flowers = ground_truth_from_world(args.world, args.mesh)
    write_csv(flowers, args.output)
    print(f"Wrote {len(flowers)} flowers to {args.output}")

    if args.compare and args.compare.exists():
        old = {f.name: f.position for f in read_csv(args.compare)}
        diffs = [np.linalg.norm(f.position - old[f.name]) for f in flowers if f.name in old]
        if diffs:
            print(f"Difference to {args.compare.name}: mean {np.mean(diffs) * 100:.1f} cm, "
                  f"max {np.max(diffs) * 100:.1f} cm over {len(diffs)} matched flowers")


if __name__ == "__main__":
    main()
