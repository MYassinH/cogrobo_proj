#!/usr/bin/env python3
"""Export the running TIAGo URDF visuals as Unity meshes and pose frame names.

Refresh robot_description.urdf from /robot_state_publisher before running this
when the Gazebo robot configuration changes.
"""

import hashlib
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parent
DESCRIPTION = ROOT / "robot_description.urdf"
RESOURCES = ROOT / "Assets/Resources"
MESH_DIRECTORY = RESOURCES / "Robot"
SHARE = Path("/opt/ros/humble/share")
FRAME_OUTPUT = WORKSPACE / "src/strawberry_greenhouse_sim/config/vr_visual_frames.json"


def numbers(value, count, default):
    result = [float(part) for part in value.split()] if value else list(default)
    if len(result) != count:
        raise ValueError(f"Expected {count} numbers: {value!r}")
    return result


def quaternion(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy]


def camera_mount(robot):
    """Compose the fixed URDF camera chain relative to the streamed head link."""
    parent = "head_2_link"
    optical = "head_front_camera_color_optical_frame"
    joints = {j.find("child").get("link"): j for j in robot.findall("joint")}
    chain = []
    current = optical
    while current != parent:
        joint = joints[current]
        if joint.get("type") != "fixed":
            raise ValueError("Robot camera mount must be fixed to the head")
        origin = joint.find("origin")
        xyz = numbers(origin.get("xyz"), 3, [0, 0, 0])
        q = quaternion(numbers(origin.get("rpy"), 3, [0, 0, 0]))
        x, y, z, w = q
        matrix = [[float(row == col) for col in range(4)] for row in range(4)]
        rotation = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                          [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                          [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
        for row in range(3):
            matrix[row][:3] = rotation[row]
            matrix[row][3] = xyz[row]
        chain.append(matrix)
        current = joint.find("parent").get("link")
    transform = [[float(row == col) for col in range(4)] for row in range(4)]
    for matrix in reversed(chain):
        transform = [[sum(transform[row][k] * matrix[k][col] for k in range(4))
                      for col in range(4)] for row in range(4)]
    # Export forward/up vectors directly: optical +Z forward, -Y up.
    return {"link": parent, "opticalFrame": optical,
            "position": [transform[row][3] for row in range(3)],
            "forward": [transform[row][2] for row in range(3)],
            "up": [-transform[row][1] for row in range(3)]}


def package_mesh(uri):
    if not uri.startswith("package://"):
        raise ValueError(f"Unsupported robot mesh URI: {uri}")
    relative = Path(uri.removeprefix("package://"))
    source = (SHARE / relative).resolve()
    if not source.is_relative_to(SHARE) or source.suffix.lower() != ".stl":
        raise ValueError(f"Unexpected robot mesh path: {uri}")
    if not source.is_file():
        raise FileNotFoundError(source)
    return source


def stl_to_obj(source, destination, scale):
    data = source.read_bytes()
    if len(data) < 84:
        raise ValueError(f"Invalid STL: {source}")
    triangle_count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * triangle_count:
        raise ValueError(f"Expected a binary STL: {source}")
    vertices = []
    indices = {}
    faces = []
    for number in range(triangle_count):
        values = struct.unpack_from("<12fH", data, 84 + 50 * number)
        face = []
        for offset in (3, 6, 9):
            x, y, z = (values[offset + axis] * scale[axis] for axis in range(3))
            # ROS X forward/Y left/Z up -> Unity Z forward/X right/Y up.
            vertex = (-y, z, x)
            if vertex not in indices:
                indices[vertex] = len(vertices) + 1
                vertices.append(vertex)
            face.append(indices[vertex])
        if len(set(face)) == 3:
            # The coordinate conversion changes handedness, so reverse winding.
            faces.append((face[0], face[2], face[1]))
    with destination.open("w", encoding="ascii") as output:
        output.write(f"# Source: {source}\n")
        for vertex in vertices:
            output.write("v {:.7g} {:.7g} {:.7g}\n".format(*vertex))
        for face in faces:
            output.write("f {} {} {}\n".format(*face))
    return len(vertices), len(faces)


def export():
    document = DESCRIPTION.read_bytes()
    robot = ET.fromstring(document)
    if robot.tag != "robot":
        raise ValueError("Expected a URDF robot description")
    materials = {}
    for material in robot.findall("material"):
        color = material.find("color")
        if color is not None:
            materials[material.get("name")] = numbers(color.get("rgba"), 4, [1] * 4)
    MESH_DIRECTORY.mkdir(parents=True, exist_ok=True)
    visuals = []
    mesh_cache = {}
    for link in robot.findall("link"):
        name = link.get("name")
        for visual in link.findall("visual"):
            geometry = visual.find("geometry")
            if geometry is None:
                continue
            origin = visual.find("origin")
            position = numbers(origin.get("xyz") if origin is not None else None, 3, [0] * 3)
            rpy = numbers(origin.get("rpy") if origin is not None else None, 3, [0] * 3)
            material = visual.find("material")
            color = [0.75, 0.75, 0.75, 1]
            if material is not None:
                color_node = material.find("color")
                color = (numbers(color_node.get("rgba"), 4, color)
                         if color_node is not None else materials.get(material.get("name"), color))
            entry = {"link": name, "position": position, "rotation": quaternion(rpy),
                     "color": color, "shape": "", "mesh": "", "size": []}
            mesh = geometry.find("mesh")
            if mesh is not None:
                uri = mesh.get("filename")
                scale = numbers(mesh.get("scale"), 3, [1] * 3)
                cache_key = (uri, tuple(scale))
                if cache_key not in mesh_cache:
                    source = package_mesh(uri)
                    mesh_id = hashlib.sha256(repr(cache_key).encode()).hexdigest()[:16]
                    destination = MESH_DIRECTORY / f"{mesh_id}.obj"
                    stl_to_obj(source, destination, scale)
                    mesh_cache[cache_key] = f"Robot/{mesh_id}"
                entry["shape"] = "mesh"
                entry["mesh"] = mesh_cache[cache_key]
            elif geometry.find("box") is not None:
                entry["shape"] = "box"
                entry["size"] = numbers(geometry.find("box").get("size"), 3, [1] * 3)
            elif geometry.find("cylinder") is not None:
                node = geometry.find("cylinder")
                entry["shape"] = "cylinder"
                entry["size"] = [float(node.get("radius")), float(node.get("length"))]
            elif geometry.find("sphere") is not None:
                entry["shape"] = "sphere"
                entry["size"] = [float(geometry.find("sphere").get("radius"))]
            else:
                raise ValueError(f"Unsupported visual geometry on {name}")
            visuals.append(entry)
    if not visuals or not any(item["link"] == "gripper_link" for item in visuals):
        raise ValueError("The robot description does not match the current TIAGo gripper configuration")
    used_meshes = {f"{item['mesh'].split('/')[-1]}.obj" for item in visuals if item["mesh"]}
    for previous in MESH_DIRECTORY.glob("*.obj"):
        if previous.name not in used_meshes:
            previous.unlink()
    manifest = {"version": 1, "robotDescriptionSha256": hashlib.sha256(document).hexdigest(),
                "visuals": visuals, "camera": camera_mount(robot)}
    (RESOURCES / "tiago_visuals.json").write_text(
        json.dumps(manifest, separators=(",", ":")) + "\n", encoding="utf-8")
    frames = list(dict.fromkeys(["base_footprint", "arm_tool_link"] +
                                [item["link"] for item in visuals]))
    FRAME_OUTPUT.write_text(json.dumps(frames, indent=2) + "\n", encoding="utf-8")
    print(f"Exported {len(visuals)} TIAGo visuals, {len(mesh_cache)} meshes, "
          f"and {len(frames)} TF frames")


if __name__ == "__main__":
    export()
