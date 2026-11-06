#!/usr/bin/env python3
"""Export the Gazebo greenhouse geometry to a Unity-friendly JSON resource."""

import csv
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


WORKSPACE = Path(__file__).resolve().parents[1]
PACKAGE = WORKSPACE / "src/strawberry_greenhouse_sim"
WORLD = PACKAGE / "worlds/strawberry_greenhouse.world"
FLOWERS = PACKAGE / "worlds/flower_ground_truth.csv"
OUTPUT = Path(__file__).resolve().parent / "Assets/Resources/greenhouse_scene.json"


def values(text, count, default):
    result = [float(value) for value in text.split()] if text else list(default)
    if len(result) != count:
        raise ValueError(f"Expected {count} values, got {result}")
    return result


def quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]


def parse_pose(element):
    x, y, z, roll, pitch, yaw = values(
        element.findtext("pose"), 6, [0, 0, 0, 0, 0, 0]
    )
    return [x, y, z], quaternion(roll, pitch, yaw)


def export():
    world = ET.parse(WORLD).getroot().find("world")
    if world is None:
        raise ValueError(f"No world in {WORLD}")
    primitives = []
    for model in world.findall("model"):
        # The current procedural world puts its static models at the origin.
        # Fail if that changes so the exported view cannot silently drift.
        model_position, model_rotation = parse_pose(model)
        if model_position != [0, 0, 0] or model_rotation != [0, 0, 0, 1]:
            raise ValueError(f"Non-origin model pose needs composition: {model.get('name')}")
        for link in model.findall("link"):
            link_position, link_rotation = parse_pose(link)
            if link_position != [0, 0, 0] or link_rotation != [0, 0, 0, 1]:
                raise ValueError(f"Non-origin link pose needs composition: {link.get('name')}")
            for visual in link.findall("visual"):
                geometry = visual.find("geometry")
                if geometry is None:
                    continue
                shape = next((kind for kind in ("box", "cylinder", "sphere")
                              if geometry.find(kind) is not None), None)
                if shape is None:
                    continue
                node = geometry.find(shape)
                if shape == "box":
                    size = values(node.findtext("size"), 3, [1, 1, 1])
                elif shape == "cylinder":
                    size = [float(node.findtext("radius")), float(node.findtext("length"))]
                else:
                    size = [float(node.findtext("radius"))]
                color = values(visual.findtext("material/diffuse"), 4, [0.7, 0.7, 0.7, 1])
                primitives.append({
                    "name": f"{model.get('name')}/{visual.get('name')}",
                    "shape": shape,
                    "position": parse_pose(visual)[0],
                    "rotation": parse_pose(visual)[1],
                    "size": size,
                    "color": color,
                    "material": visual.findtext("material/script/name") or "",
                })

    plants = []
    for include in world.findall("include"):
        if include.findtext("uri") != "model://textured_strawberry_trial":
            continue
        position, rotation = parse_pose(include)
        plants.append({"name": include.findtext("name"), "position": position,
                       "rotation": rotation})

    with FLOWERS.open(newline="", encoding="utf-8") as source:
        flowers = [
            {"name": row["name"], "position": [float(row[axis]) for axis in ("x", "y", "z")],
             "stage": row["stage"]}
            for row in csv.DictReader(source)
        ]
    if len(plants) != 16 or len(flowers) != 32:
        raise ValueError(f"Expected 16 plants and 32 flowers, got {len(plants)} and {len(flowers)}")
    if not any(item["name"] == "flower_left_01_1" for item in flowers):
        raise ValueError("Default VR flower is missing")
    scene = {"primitives": primitives, "plants": plants, "flowers": flowers,
             "selectedFlower": "flower_left_01_1"}
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(scene, separators=(",", ":")) + "\n", encoding="utf-8")
    print(f"Exported {len(primitives)} visuals, {len(plants)} plants and "
          f"{len(flowers)} flowers to {OUTPUT}")


if __name__ == "__main__":
    export()
