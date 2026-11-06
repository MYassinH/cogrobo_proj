"""Flower ground truth taken directly from the plant mesh and the world file.

The greenhouse world places the same Plant2Sim mesh (``AG06_7.dae``) 16 times.
The mesh's ``flower1`` node holds both blossoms of a plant. This module splits that
node into its two blossoms and measures, in the mesh frame:

* the blossom centre (area-weighted centroid of the petal triangles),
* the facing direction (plane normal, oriented away from the flower stalk),
* the diameter.

It then applies each plant's ``<include>`` pose from the world file to get the
world-frame ground truth. Blossom index 0 is the lower blossom and index 1 the upper
one, matching the names in the team's ``flower_ground_truth.csv``.

Only NumPy and the standard library are needed, so this runs without ROS.
"""

import csv
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .geometry import frame_from_normal, matrix_to_quaternion, matrix_to_rpy, rpy_to_matrix

COLLADA_NS = "{http://www.collada.org/2005/11/COLLADASchema}"
PLANT_MODEL_URI = "model://textured_strawberry_trial"
CSV_FIELDS = ("name", "x", "y", "z", "roll", "pitch", "yaw", "stage",
              "nx", "ny", "nz", "qx", "qy", "qz", "qw", "diameter")


@dataclass
class SubMesh:
    """Triangles of one COLLADA node, in the mesh (model) frame."""

    name: str
    triangles: np.ndarray            # (T, 3, 3) vertex positions
    uvs: np.ndarray = None           # (T, 3, 2) texture coordinates, or None
    texture: str = ""                # image file name used by the node's material


@dataclass
class Blossom:
    center: np.ndarray
    normal: np.ndarray
    diameter: float


@dataclass
class FlowerTruth:
    name: str
    position: np.ndarray
    normal: np.ndarray
    diameter: float
    stage: str = "open"
    plant: str = ""
    extra: dict = field(default_factory=dict)

    def rotation(self):
        return frame_from_normal(self.normal)


# ----------------------------------------------------------------------------- COLLADA

def _floats(text):
    return np.array(text.split(), dtype=float)


def load_dae(dae_path):
    """Load every node of a COLLADA file into ``SubMesh`` objects (node transforms applied).

    Handles the subset Blender 2.8 exports: one ``<matrix>`` per node, ``<triangles>``
    primitives, and VERTEX/NORMAL/TEXCOORD inputs. That is what Gazebo Classic reads
    for ``<submesh>`` too.
    """
    root = ET.parse(str(dae_path)).getroot()
    geometries = {g.get("id"): g for g in root.iter(COLLADA_NS + "geometry")}

    # material id -> texture file name (via effect -> surface -> image)
    images = {}
    for image in root.iter(COLLADA_NS + "image"):
        init = image.find(COLLADA_NS + "init_from")
        if init is not None and init.text:
            images[image.get("id")] = Path(init.text.strip()).name
    effect_texture = {}
    for effect in root.iter(COLLADA_NS + "effect"):
        init = effect.find(f".//{COLLADA_NS}surface/{COLLADA_NS}init_from")
        if init is not None and init.text:
            effect_texture[effect.get("id")] = images.get(init.text.strip(), init.text.strip())
    material_texture = {}
    for material in root.iter(COLLADA_NS + "material"):
        inst = material.find(COLLADA_NS + "instance_effect")
        if inst is not None:
            material_texture[material.get("id")] = effect_texture.get(inst.get("url", "#")[1:], "")

    meshes = {}
    for node in root.iter(COLLADA_NS + "node"):
        inst = node.find(COLLADA_NS + "instance_geometry")
        if inst is None:
            continue
        matrix_el = node.find(COLLADA_NS + "matrix")
        matrix = _floats(matrix_el.text).reshape(4, 4) if matrix_el is not None else np.eye(4)
        mesh = geometries[inst.get("url")[1:]].find(COLLADA_NS + "mesh")
        sources = {s.get("id"): s for s in mesh.findall(COLLADA_NS + "source")}
        vertices_el = mesh.find(COLLADA_NS + "vertices")
        pos_source = vertices_el.find(COLLADA_NS + "input").get("source")[1:]

        def source_array(source_id):
            src = sources[source_id]
            accessor = src.find(f"{COLLADA_NS}technique_common/{COLLADA_NS}accessor")
            stride = int(accessor.get("stride", "3"))
            return _floats(src.find(COLLADA_NS + "float_array").text).reshape(-1, stride)

        positions = source_array(pos_source)[:, :3]
        positions = positions @ matrix[:3, :3].T + matrix[:3, 3]

        tris, uvs, texture = [], [], ""
        for prim in mesh.findall(COLLADA_NS + "triangles"):
            inputs = prim.findall(COLLADA_NS + "input")
            stride = max(int(i.get("offset")) for i in inputs) + 1
            idx = np.array(prim.find(COLLADA_NS + "p").text.split(), dtype=int).reshape(-1, 3, stride)
            for inp in inputs:
                semantic = inp.get("semantic")
                offset = int(inp.get("offset"))
                if semantic == "VERTEX":
                    tris.append(positions[idx[:, :, offset]])
                elif semantic == "TEXCOORD" and inp.get("set", "0") == "0":
                    uvs.append(source_array(inp.get("source")[1:])[:, :2][idx[:, :, offset]])
            symbol = prim.get("material", "")
            for im in inst.iter(COLLADA_NS + "instance_material"):
                if im.get("symbol") == symbol:
                    texture = material_texture.get(im.get("target", "#")[1:], "")
        name = node.get("id") or node.get("name")
        meshes[name] = SubMesh(
            name=name,
            triangles=np.concatenate(tris) if tris else np.zeros((0, 3, 3)),
            uvs=np.concatenate(uvs) if uvs else None,
            texture=texture,
        )
    return meshes


def _single_linkage_labels(points, distance):
    """Connected components of points closer than `distance` (small N, no SciPy needed)."""
    n = len(points)
    labels = -np.ones(n, dtype=int)
    current = 0
    for seed in range(n):
        if labels[seed] >= 0:
            continue
        labels[seed] = current
        stack = [seed]
        while stack:
            i = stack.pop()
            near = np.where((labels < 0) & (np.linalg.norm(points - points[i], axis=1) < distance))[0]
            labels[near] = current
            stack.extend(near.tolist())
        current += 1
    return labels


def blossoms_from_mesh(meshes, flower_node="flower1", stem_node="branch1", cluster_distance=0.02):
    """Split the flower node into blossoms and measure centre, normal and diameter.

    Petals are double-sided textured quads, so their stored normals cancel out and
    cannot tell front from back. The facing direction is therefore oriented away
    from the nearest part of the stalk (``branch1``), which attaches behind the
    blossom.
    """
    flower = meshes[flower_node]
    stem_points = meshes[stem_node].triangles.reshape(-1, 3)
    tri_centers = flower.triangles.mean(axis=1)
    labels = _single_linkage_labels(tri_centers, cluster_distance)
    blossoms = []
    for label in np.unique(labels):
        tris = flower.triangles[labels == label]
        edge1 = tris[:, 1] - tris[:, 0]
        edge2 = tris[:, 2] - tris[:, 0]
        area = 0.5 * np.linalg.norm(np.cross(edge1, edge2), axis=1)
        center = (tris.mean(axis=1) * area[:, None]).sum(axis=0) / area.sum()
        pts = tris.reshape(-1, 3)
        _, _, vt = np.linalg.svd(pts - center, full_matrices=False)
        normal = vt[2]
        nearest = np.argsort(np.linalg.norm(stem_points - center, axis=1))[:30]
        stalk = stem_points[nearest].mean(axis=0)
        if np.dot(normal, center - stalk) < 0:
            normal = -normal
        offsets = pts - center
        radial = np.linalg.norm(offsets - np.outer(offsets @ normal, normal), axis=1)
        diameter = 2.0 * float(np.percentile(radial, 95))
        blossoms.append(Blossom(center=center, normal=normal / np.linalg.norm(normal),
                                diameter=diameter))
    blossoms.sort(key=lambda b: b.center[2])  # index 0 = lower blossom, as in the team CSV
    return blossoms


# ----------------------------------------------------------------------------- world file

def parse_pose(text):
    values = [float(v) for v in (text or "0 0 0 0 0 0").split()]
    values += [0.0] * (6 - len(values))
    return np.array(values[:3]), rpy_to_matrix(*values[3:6])


def plant_poses(world_path, model_uri=PLANT_MODEL_URI):
    """(include name, rotation, translation) for each plant included in the world."""
    root = ET.parse(str(world_path)).getroot()
    plants = []
    for include in root.iter("include"):
        uri = include.findtext("uri", "").strip()
        if uri != model_uri:
            continue
        translation, rotation = parse_pose(include.findtext("pose"))
        plants.append((include.findtext("name", "").strip(), rotation, translation))
    return plants


def flower_name(plant_name, index):
    """``strawberry_left_03`` + 1 -> ``flower_left_03_1`` (the team's naming)."""
    match = re.match(r"strawberry_(.+)$", plant_name)
    stem = match.group(1) if match else plant_name
    return f"flower_{stem}_{index}"


def ground_truth_from_world(world_path, dae_path, model_uri=PLANT_MODEL_URI):
    blossoms = blossoms_from_mesh(load_dae(dae_path))
    flowers = []
    for plant, rotation, translation in plant_poses(world_path, model_uri):
        for index, blossom in enumerate(blossoms):
            flowers.append(FlowerTruth(
                name=flower_name(plant, index),
                position=rotation @ blossom.center + translation,
                normal=rotation @ blossom.normal,
                diameter=blossom.diameter,
                plant=plant,
            ))
    return flowers


# ----------------------------------------------------------------------------- CSV

def write_csv(flowers, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(CSV_FIELDS)
        for f in flowers:
            rot = f.rotation()
            roll, pitch, yaw = matrix_to_rpy(rot)
            q = matrix_to_quaternion(rot)
            writer.writerow([
                f.name, *(f"{v:.4f}" for v in f.position),
                f"{roll:.4f}", f"{pitch:.4f}", f"{yaw:.4f}", f.stage,
                *(f"{v:.4f}" for v in f.normal), *(f"{v:.5f}" for v in q),
                f"{f.diameter:.4f}",
            ])


def read_csv(path):
    """Read either this module's CSV or the team's original one (no normal columns).

    Rows without a normal get ``normal = None``; position-only evaluation still works.
    """
    flowers = []
    with Path(path).open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            position = np.array([float(row["x"]), float(row["y"]), float(row["z"])])
            normal = None
            if row.get("nx") not in (None, ""):
                normal = np.array([float(row["nx"]), float(row["ny"]), float(row["nz"])])
            diameter = float(row["diameter"]) if row.get("diameter") not in (None, "") else 0.035
            flowers.append(FlowerTruth(name=row["name"], position=position, normal=normal,
                                       diameter=diameter, stage=row.get("stage", "open") or "open"))
    return flowers
