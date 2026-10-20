#!/usr/bin/env python3
"""Generate a lightweight Gazebo Classic strawberry greenhouse and flower labels."""

import csv
import math
from pathlib import Path
import xml.etree.ElementTree as ET


PACKAGE = Path(__file__).resolve().parents[1]
WORLD = PACKAGE / "worlds" / "strawberry_greenhouse.world"
LABELS = PACKAGE / "worlds" / "flower_ground_truth.csv"


def add(parent, tag, value=None, **attributes):
    node = ET.SubElement(parent, tag, {key: str(val) for key, val in attributes.items()})
    if value is not None:
        node.text = str(value)
    return node


def rgba(values):
    return " ".join(str(value) for value in values)


def primitive(parent, name, shape, dimensions, pose, color, collision=False,
              material_name=None, transparency=None, emissive=None):
    part = parent.find("link[@name='body']")
    if part is None:
        part = add(parent, "link", name="body")
    visual = add(part, "visual", name=f"{name}_visual")
    add(visual, "pose", pose)
    add(visual, "cast_shadows", "false")
    geometry = add(visual, "geometry")
    if shape == "box":
        add(add(geometry, "box"), "size", dimensions)
    elif shape == "sphere":
        add(add(geometry, "sphere"), "radius", dimensions)
    elif shape == "cylinder":
        cylinder = add(geometry, "cylinder")
        add(cylinder, "radius", dimensions[0])
        add(cylinder, "length", dimensions[1])
    material = add(visual, "material")
    add(material, "ambient", rgba(color))
    add(material, "diffuse", rgba(color))
    if emissive is not None:
        add(material, "emissive", rgba(emissive))
    if material_name:
        script = add(material, "script")
        add(script, "uri", "model://greenhouse_materials/materials/scripts")
        add(script, "uri", "model://greenhouse_materials/materials/textures")
        add(script, "name", f"Greenhouse/{material_name}")
    if transparency is not None:
        add(visual, "transparency", transparency)
    if collision:
        col = add(part, "collision", name=f"{name}_collision")
        add(col, "pose", pose)
        col_geometry = add(col, "geometry")
        if shape == "box":
            add(add(col_geometry, "box"), "size", dimensions)
        elif shape == "sphere":
            add(add(col_geometry, "sphere"), "radius", dimensions)
        else:
            cylinder = add(col_geometry, "cylinder")
            add(cylinder, "radius", dimensions[0])
            add(cylinder, "length", dimensions[1])
    return part


def model(world, name, pose="0 0 0 0 0 0"):
    item = add(world, "model", name=name)
    add(item, "static", "true")
    add(item, "pose", pose)
    return item


def collision_box(parent, name, dimensions, pose):
    part = parent.find("link[@name='body']")
    if part is None:
        part = add(parent, "link", name="body")
    col = add(part, "collision", name=name)
    add(col, "pose", pose)
    add(add(add(col, "geometry"), "box"), "size", dimensions)


def add_ground(world):
    """Keep Gazebo's flat collision plane under one sand-colored ground finish."""
    ground = model(world, "greenhouse_ground_finish")
    primitive(ground, "gravel_surround", "box", "15.0 9.5 0.004",
              "2.5 0 0.002 0 0 0", (1, 1, 1, 1),
              material_name="Gravel")


def add_greenhouse(world):
    """Glazed gable enclosure around the existing 9.9 by 5.3 metre frame."""
    structure = model(world, "greenhouse_structure")
    metal = (0.56, 0.62, 0.60, 1)
    # Gazebo Classic's depth renderer stalls on transparent panels on this host.
    # Pale opaque polycarbonate keeps an enclosed appearance and reliable sensors.
    glazing = (0.82, 0.88, 0.82, 1)
    base = (0.42, 0.48, 0.45, 1)
    stations = (-2.4, 0.05, 2.5, 4.95, 7.4)
    eave = 2.8
    ridge = 3.65
    half_width = 2.65
    roof_roll = math.atan2(ridge - eave, half_width)
    roof_span = math.hypot(half_width, ridge - eave)

    for x in stations:
        for y in (-half_width, half_width):
            primitive(structure, f"post_{x}_{y}", "box", "0.07 0.07 2.8",
                      f"{x} {y} 1.4 0 0 0", metal, collision=True)
        primitive(structure, f"eave_crossbar_{x}", "box", "0.06 5.3 0.06",
                  f"{x} 0 {eave} 0 0 0", metal)
        for side, roll in (("north", roof_roll), ("south", -roof_roll)):
            y = -half_width / 2 if side == "north" else half_width / 2
            primitive(structure, f"rafter_{side}_{x}", "box",
                      f"0.065 {roof_span + 0.04:.3f} 0.065",
                      f"{x} {y:.3f} {(ridge + eave) / 2:.3f} {roll:.5f} 0 0",
                      metal)

    for y in (-half_width, half_width):
        label = "north" if y < 0 else "south"
        primitive(structure, f"eave_rail_{label}", "box", "9.9 0.065 0.065",
                  f"2.5 {y} {eave} 0 0 0", metal)
        primitive(structure, f"base_rail_{label}", "box", "9.9 0.07 0.07",
                  f"2.5 {y} 0.52 0 0 0", metal)
        for bay in range(len(stations) - 1):
            x = (stations[bay] + stations[bay + 1]) / 2
            primitive(structure, f"side_base_{label}_{bay}", "box",
                      "2.38 0.035 0.49", f"{x} {y} 0.245 0 0 0", base,
                      collision=True)
            primitive(structure, f"side_glazing_{label}_{bay}", "box",
                      "2.38 0.012 2.22", f"{x} {y} 1.66 0 0 0",
                      glazing, collision=True, emissive=(0.24, 0.29, 0.25, 1))
            primitive(structure, f"side_midrail_{label}_{bay}", "box",
                      "2.38 0.04 0.04", f"{x} {y} 1.67 0 0 0", metal)

    primitive(structure, "ridge_rail", "box", "9.9 0.07 0.07",
              f"2.5 0 {ridge} 0 0 0", metal)
    for side, roll in (("north", roof_roll), ("south", -roof_roll)):
        y = -half_width / 2 if side == "north" else half_width / 2
        for bay in range(len(stations) - 1):
            x = (stations[bay] + stations[bay + 1]) / 2
            primitive(structure, f"roof_panel_{side}_{bay}", "box",
                      f"2.38 {roof_span - 0.08:.3f} 0.018",
                      f"{x} {y:.3f} {(ridge + eave) / 2:.3f} {roll:.5f} 0 0",
                      glazing, emissive=(0.24, 0.29, 0.25, 1))

    # Both ends have a 2.2 m wide, 2.2 m high doorway on the centre aisle.
    for x, end in ((-2.4, "west"), (7.4, "east")):
        for side, y in (("north", -1.88), ("south", 1.88)):
            primitive(structure, f"end_base_{end}_{side}", "box",
                      "0.035 1.48 0.49", f"{x} {y} 0.245 0 0 0",
                      base, collision=True)
            primitive(structure, f"end_glazing_{end}_{side}", "box",
                      "0.012 1.48 2.22", f"{x} {y} 1.66 0 0 0",
                      glazing, collision=True, emissive=(0.24, 0.29, 0.25, 1))
            primitive(structure, f"door_jamb_{end}_{side}", "box",
                      "0.07 0.07 2.2", f"{x} {(-1.1 if y < 0 else 1.1)} 1.1 0 0 0",
                      metal)
        primitive(structure, f"door_header_{end}", "box",
                  "0.07 2.27 0.07", f"{x} 0 2.2 0 0 0", metal)
        primitive(structure, f"upper_end_glazing_{end}", "box",
                  "0.012 5.22 0.52", f"{x} 0 2.52 0 0 0",
                  glazing, emissive=(0.24, 0.29, 0.25, 1))
        # Narrow vertical glazing pieces follow the gable without crossing the roof.
        for segment in range(11):
            y = -2.4 + segment * 0.48
            top = ridge - (ridge - eave) * (abs(y) + 0.24) / half_width
            height = max(0.03, top - eave)
            primitive(structure, f"gable_{end}_{segment}", "box",
                      f"0.012 0.47 {height:.3f}",
                      f"{x} {y:.2f} {eave + height / 2:.3f} 0 0 0",
                      glazing, emissive=(0.24, 0.29, 0.25, 1))


def add_planter(world, side, bed_y):
    """One timber trough per plant row; the original solid collision stays put."""
    bed = model(world, f"{side}_raised_bed")
    collision_box(bed, "solid_bed_collision", "8.3 0.85 0.34",
                  f"2.5 {bed_y} 0.17 0 0 0")
    soil = model(world, f"{side}_soil")
    for index in range(8):
        x = -1.58 + (index + 0.5) * 1.02
        primitive(soil, f"soil_{index}", "box", "1.02 0.71 0.326",
                  f"{x:.3f} {bed_y} 0.17 0 0 0", (1, 1, 1, 1),
                  material_name="Soil")
    for edge, offset in (("outside", -0.39), ("inside", 0.39)):
        primitive(bed, f"long_wall_{edge}", "box", "8.3 0.07 0.34",
                  f"2.5 {bed_y + offset} 0.17 0 0 0", (1, 1, 1, 1),
                  material_name="Wood")
    for end, x in (("west", -1.615), ("east", 6.615)):
        primitive(bed, f"end_wall_{end}", "box", "0.07 0.85 0.34",
                  f"{x} {bed_y} 0.17 0 0 0", (1, 1, 1, 1),
                  material_name="Wood")
    for edge, offset in (("outside", -0.387), ("inside", 0.387)):
        primitive(bed, f"long_rim_{edge}", "box", "8.3 0.08 0.046",
                  f"2.5 {bed_y + offset} 0.351 0 0 0", (1, 1, 1, 1),
                  material_name="Wood")
    for end, x in (("west", -1.61), ("east", 6.61)):
        primitive(bed, f"end_rim_{end}", "box", "0.08 0.85 0.046",
                  f"{x} {bed_y} 0.351 0 0 0", (1, 1, 1, 1),
                  material_name="Wood")
    # The short battens make the long trough look built from repeated timber sections.
    for index in range(9):
        x = -1.61 + index * (8.22 / 8)
        for label, y in (("outer", bed_y - 0.43),
                         ("inner", bed_y + 0.43)):
            primitive(bed, f"batten_{label}_{index}", "box",
                      "0.055 0.028 0.34", f"{x:.3f} {y:.3f} 0.17 0 0 0",
                      (0.34, 0.26, 0.18, 1))
    return bed


FLOWER_SURFACE_POINTS = (
    # Approximate mesh-local surface points measured from the first trial plant.
    (0.061, 0.094, 0.209),
    (-0.029, 0.009, 0.356),
)
PLANT_YAW_VARIATION_DEG = (-6, 0, 4, -3, 7, -7, 5, -4)


def textured_plant(world, side, index, bed_y, plant_x, labels):
    """Place one aisle-facing mesh and transform its two flower annotations."""
    x = plant_x + 0.01
    y = bed_y + (-0.162 if side == "left" else 0.162)
    z = 0.332
    yaw = (math.pi if side == "left" else 0.0) + math.radians(
        PLANT_YAW_VARIATION_DEG[index]
    )
    include = add(world, "include")
    add(include, "uri", "model://textured_strawberry_trial")
    add(include, "name", f"strawberry_{side}_{index:02d}")
    add(include, "pose", f"{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.8f}")
    for flower_index, (local_x, local_y, local_z) in enumerate(
        FLOWER_SURFACE_POINTS
    ):
        flower_x = x + local_x * math.cos(yaw) - local_y * math.sin(yaw)
        flower_y = y + local_x * math.sin(yaw) + local_y * math.cos(yaw)
        labels.append((
            f"flower_{side}_{index:02d}_{flower_index}",
            f"{flower_x:.3f}", f"{flower_y:.3f}", f"{z + local_z:.3f}",
            "0", "0", "0", "open",
        ))


def create_world():
    root = ET.Element("sdf", version="1.6")
    world = add(root, "world", name="strawberry_greenhouse")
    add(world, "gravity", "0 0 -9.8")
    gui = add(world, "gui", fullscreen="false")
    add(gui, "plugin", name="strawberry_drive_panel",
        filename="libstrawberry_gazebo_drive_panel.so")
    # Keep Gazebo's entity state services available for scene inspection.
    add(world, "plugin", name="gazebo_ros_state", filename="libgazebo_ros_state.so")
    for model_uri in ("model://sun", "model://ground_plane"):
        include = add(world, "include")
        add(include, "uri", model_uri)

    add_ground(world)
    add_greenhouse(world)
    labels = []
    for side, bed_y in (("left", 1.55), ("right", -1.55)):
        add_planter(world, side, bed_y)
        for index in range(8):
            plant_x = -0.85 + index * 0.95
            textured_plant(world, side, index, bed_y, plant_x, labels)

    ET.indent(root, space="  ")
    WORLD.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(WORLD, encoding="utf-8", xml_declaration=True)
    with LABELS.open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(("name", "x", "y", "z", "roll", "pitch", "yaw", "stage"))
        writer.writerows(labels)
    print(f"Wrote {WORLD} with {len(labels)} flower targets")


if __name__ == "__main__":
    create_world()
