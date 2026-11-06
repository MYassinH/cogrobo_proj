"""Offline RGB-D renderer of the greenhouse plants, for testing without Gazebo.

This is a test aid, not a Gazebo replacement. It rasterises the same Plant2Sim mesh
and textures at the 16 plant poses read from the world file, plus flat-coloured beds,
floor and walls, from TIAGo-like head-camera viewpoints. Because it uses the same
geometry as the world, its ground truth is exact, which makes it useful for checking
the pose estimator and the auto-labeller before running the simulation.

Output uses the dataset format in ``labeling.py``, so ``evaluate_dataset`` and
``train_yolo`` read it directly.

    python3 -m strawberry_flower_vision.tools.render_scene --frames 40 --output /tmp/render_test
"""

import argparse
from pathlib import Path

import cv2
import numpy as np
from tqdm import tqdm

from strawberry_flower_vision.geometry import CameraIntrinsics, invert_transform
from strawberry_flower_vision.ground_truth import ground_truth_from_world, load_dae, plant_poses
from strawberry_flower_vision.labeling import auto_label, save_frame, write_dataset_yaml

PLANT_NODES = ("branch1", "leaf1", "leaf2", "leaf3", "flower1")  # as in model.sdf
SUN_DIRECTION = np.array([-0.5, 0.1, -0.9])                       # Gazebo default sun


# ----------------------------------------------------------------------------- scene

class Mesh:
    """Triangles with either a texture (uv + RGBA image) or a flat colour."""

    def __init__(self, triangles, uvs=None, texture=None, color=(0.5, 0.5, 0.5), noise=0.0):
        self.triangles = np.asarray(triangles, float)
        self.uvs = uvs
        self.texture = texture
        self.color = np.asarray(color, float)
        self.noise = noise


def box_triangles(center, size, tile=0.25):
    """Box surface as triangles, each face split into tiles of at most `tile` metres
    so that faces close to the camera are not dropped by near-plane culling."""
    center = np.asarray(center, float)
    half = np.asarray(size, float) / 2.0
    tris = []
    for axis in range(3):
        a1, a2 = [a for a in range(3) if a != axis]
        n1 = max(1, int(np.ceil(2 * half[a1] / tile)))
        n2 = max(1, int(np.ceil(2 * half[a2] / tile)))
        s1 = np.linspace(-half[a1], half[a1], n1 + 1)
        s2 = np.linspace(-half[a2], half[a2], n2 + 1)
        for sign in (-1, 1):
            for i in range(n1):
                for j in range(n2):
                    quad = []
                    for c1, c2 in ((s1[i], s2[j]), (s1[i + 1], s2[j]), (s1[i + 1], s2[j + 1]), (s1[i], s2[j + 1])):
                        p = np.zeros(3)
                        p[axis] = sign * half[axis]
                        p[a1], p[a2] = c1, c2
                        quad.append(center + p)
                    tris += [[quad[0], quad[1], quad[2]], [quad[0], quad[2], quad[3]]]
    return np.array(tris)


def build_scene(world_path, dae_path, texture_dir):
    meshes = []
    submeshes = load_dae(dae_path)
    textures = {}
    for name in PLANT_NODES:
        tex_name = submeshes[name].texture
        image = cv2.imread(str(Path(texture_dir) / tex_name), cv2.IMREAD_UNCHANGED)
        if image is None:
            raise FileNotFoundError(Path(texture_dir) / tex_name)
        if image.shape[2] == 3:
            image = np.dstack([image, np.full(image.shape[:2], 255, np.uint8)])
        textures[name] = image
    for _, rotation, translation in plant_poses(world_path):
        for name in PLANT_NODES:
            sm = submeshes[name]
            tris = sm.triangles @ rotation.T + translation
            meshes.append(Mesh(tris, sm.uvs, textures[name]))
    # Floor, planters and walls as in generate_world.py (flat colours).
    meshes.append(Mesh(box_triangles((2.5, 0, -0.01), (15, 9.5, 0.02)), color=(0.62, 0.55, 0.42), noise=0.05))
    for bed_y in (1.55, -1.55):
        meshes.append(Mesh(box_triangles((2.5, bed_y, 0.17), (8.2, 0.71, 0.326)), color=(0.36, 0.25, 0.16), noise=0.08))
        for off in (-0.39, 0.39):
            meshes.append(Mesh(box_triangles((2.5, bed_y + off, 0.17), (8.3, 0.07, 0.34)), color=(0.55, 0.40, 0.25), noise=0.04))
    for wall_y in (2.65, -2.65):
        meshes.append(Mesh(box_triangles((2.5, wall_y, 1.4), (9.9, 0.02, 2.8)), color=(0.70, 0.76, 0.70)))
    for wall_x in (-2.4, 7.4):
        meshes.append(Mesh(box_triangles((wall_x, 0, 1.4), (0.02, 5.3, 2.8)), color=(0.70, 0.76, 0.70)))
    return meshes


# ----------------------------------------------------------------------------- rasteriser

def render(meshes, intr, camera_to_world, rng, chunk=4000):
    """Z-buffer rasteriser with alpha-tested textures. Returns (bgr uint8, depth float)."""
    world_to_camera = invert_transform(camera_to_world)
    width, height = intr.width, intr.height
    frag_pix, frag_z, frag_rgb = [], [], []
    light = -SUN_DIRECTION / np.linalg.norm(SUN_DIRECTION)

    for mesh in meshes:
        tris_w = mesh.triangles
        tris = tris_w @ world_to_camera[:3, :3].T + world_to_camera[:3, 3]
        z = tris[:, :, 2]
        keep = (z > 0.05).all(axis=1) & (z < 12).all(axis=1)
        if not keep.any():
            continue
        idx = np.nonzero(keep)[0]
        tris, tris_w = tris[idx], tris_w[idx]
        u = intr.fx * tris[:, :, 0] / tris[:, :, 2] + intr.cx
        v = intr.fy * tris[:, :, 1] / tris[:, :, 2] + intr.cy
        x0 = np.floor(u.min(1)).astype(int)
        x1 = np.ceil(u.max(1)).astype(int)
        y0 = np.floor(v.min(1)).astype(int)
        y1 = np.ceil(v.max(1)).astype(int)
        onscreen = (x1 >= 0) & (x0 < width) & (y1 >= 0) & (y0 < height)
        x0, y0 = np.maximum(x0, 0), np.maximum(y0, 0)
        x1, y1 = np.minimum(x1, width - 1), np.minimum(y1, height - 1)
        sel = np.nonzero(onscreen)[0]
        if len(sel) == 0:
            continue
        normals = np.cross(tris_w[:, 1] - tris_w[:, 0], tris_w[:, 2] - tris_w[:, 0])
        normals /= np.linalg.norm(normals, axis=1, keepdims=True) + 1e-12
        shade = 0.45 + 0.55 * np.abs(normals @ light)
        size = np.maximum(x1 - x0, y1 - y0) + 1
        # Bucket triangles by on-screen size and rasterise each bucket vectorised.
        for k in (2, 4, 8, 16, 32, 64, 128, 256, 512, 1024):
            bucket = sel[(size[sel] <= k) & (size[sel] > k // 2 if k > 2 else True)]
            step = max(1, chunk * 64 // (k * k))
            for start in range(0, len(bucket), step):
                b = bucket[start:start + step]
                gy, gx = np.mgrid[0:k, 0:k]
                px = x0[b, None] + gx.ravel()[None, :]
                py = y0[b, None] + gy.ravel()[None, :]
                pu, pv = px + 0.0, py + 0.0
                ua, va = u[b], v[b]
                det = (va[:, 1] - va[:, 2]) * (ua[:, 0] - ua[:, 2]) + (ua[:, 2] - ua[:, 1]) * (va[:, 0] - va[:, 2])
                ok_det = np.abs(det) > 1e-9
                det = np.where(ok_det, det, 1.0)
                l0 = ((va[:, 1, None] - va[:, 2, None]) * (pu - ua[:, 2, None]) +
                      (ua[:, 2, None] - ua[:, 1, None]) * (pv - va[:, 2, None])) / det[:, None]
                l1 = ((va[:, 2, None] - va[:, 0, None]) * (pu - ua[:, 2, None]) +
                      (ua[:, 0, None] - ua[:, 2, None]) * (pv - va[:, 2, None])) / det[:, None]
                l2 = 1.0 - l0 - l1
                inside = (l0 >= 0) & (l1 >= 0) & (l2 >= 0) & ok_det[:, None]
                inside &= (px >= 0) & (px < width) & (py >= 0) & (py < height)
                if not inside.any():
                    continue
                ti, pi = np.nonzero(inside)
                lam = np.stack([l0[ti, pi], l1[ti, pi], l2[ti, pi]], axis=1)
                zt = tris[b[ti], :, 2]
                inv_z = (lam / zt).sum(axis=1)
                depth = 1.0 / inv_z
                if mesh.texture is not None:
                    uv = mesh.uvs[idx[b[ti]]]
                    persp = (lam / zt)[:, :, None] * uv
                    uvp = persp.sum(axis=1) / inv_z[:, None]
                    tex = mesh.texture
                    th, tw = tex.shape[:2]
                    tx = np.clip((uvp[:, 0] % 1.0) * (tw - 1), 0, tw - 1).astype(int)
                    ty = np.clip((1.0 - (uvp[:, 1] % 1.0)) * (th - 1), 0, th - 1).astype(int)
                    texel = tex[ty, tx]
                    opaque = texel[:, 3] > 128          # alpha_rejection greater 128
                    rgb = texel[:, :3].astype(float)
                else:
                    opaque = np.ones(len(ti), bool)
                    base = mesh.color[::-1] * 255.0      # BGR
                    jitter = 1.0 + mesh.noise * rng.standard_normal(len(ti))
                    rgb = base[None, :] * jitter[:, None]
                rgb = rgb * shade[b[ti], None]
                frag_pix.append((py[ti, pi] * width + px[ti, pi])[opaque])
                frag_z.append(depth[opaque])
                frag_rgb.append(rgb[opaque])

    image = np.zeros((height * width, 3))
    zbuf = np.full(height * width, np.nan)
    if frag_pix:
        pix = np.concatenate(frag_pix)
        zz = np.concatenate(frag_z)
        col = np.concatenate(frag_rgb)
        order = np.lexsort((zz, pix))
        pix, zz, col = pix[order], zz[order], col[order]
        first = np.ones(len(pix), bool)
        first[1:] = pix[1:] != pix[:-1]
        zbuf[pix[first]] = zz[first]
        image[pix[first]] = col[first]
    bgr = np.clip(image, 0, 255).astype(np.uint8).reshape(height, width, 3)
    return bgr, zbuf.reshape(height, width).astype(np.float32)


# ----------------------------------------------------------------------------- viewpoints

def look_at(eye, target, up=(0, 0, 1)):
    """Camera-to-world transform for an optical frame (z forward, x right, y down)."""
    z = np.asarray(target, float) - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, up)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    t = np.eye(4)
    t[:3, :3] = np.column_stack([x, y, z])
    t[:3, 3] = eye
    return t


def head_viewpoint(flowers, rng):
    """A TIAGo-like head view: camera in the aisle at head height, looking at a plant."""
    target_flower = flowers[rng.integers(len(flowers))]
    side = 1.0 if target_flower.position[1] > 0 else -1.0
    eye = np.array([
        target_flower.position[0] + rng.uniform(-0.35, 0.35),
        side * rng.uniform(0.25, 0.75),
        rng.uniform(0.95, 1.3),
    ])
    target = target_flower.position + rng.uniform(-0.12, 0.12, 3) * np.array([1, 1, 0.5])
    return look_at(eye, target)


def add_depth_noise(depth, rng, sigma_scale=0.0012, quantize_mm=1.0, edge_dropout=0.3):
    """Simple structured-light model: noise grows with z^2, holes at depth edges."""
    noisy = depth + sigma_scale * depth ** 2 * rng.standard_normal(depth.shape)
    if quantize_mm:
        noisy = np.round(noisy * 1000.0 / quantize_mm) * quantize_mm / 1000.0
    filled = np.nan_to_num(depth, nan=0.0)
    edges = np.abs(cv2.Laplacian(filled, cv2.CV_32F)) > 0.05
    drop = edges & (rng.random(depth.shape) < edge_dropout)
    noisy[drop] = np.nan
    return noisy.astype(np.float32)


def main(argv=None):
    here = Path(__file__).resolve().parents[2]
    sim = here.parent / "strawberry_greenhouse_sim"
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--world", type=Path, default=sim / "worlds" / "strawberry_greenhouse.world")
    parser.add_argument("--model-dir", type=Path, default=sim / "models" / "textured_strawberry_trial")
    parser.add_argument("--frames", type=int, default=30)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--noise", action="store_true", help="Add structured-light depth noise")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--hfov-deg", type=float, default=63.0, help="TIAGo Astra model uses 63 degrees")
    args = parser.parse_args(argv)

    rng = np.random.default_rng(args.seed)
    dae = args.model_dir / "meshes" / "AG06_7.dae"
    meshes = build_scene(args.world, dae, args.model_dir / "materials" / "textures")
    flowers = ground_truth_from_world(args.world, dae)
    intr = CameraIntrinsics.from_fov(640, 480, np.radians(args.hfov_deg))
    for i in tqdm(range(args.frames), desc="rendering"):
        camera_to_world = head_viewpoint(flowers, rng)
        bgr, depth = render(meshes, intr, camera_to_world, rng)
        clean_depth = depth
        if args.noise:
            depth = add_depth_noise(depth, rng)
        labels = auto_label(bgr, clean_depth, intr, invert_transform(camera_to_world), flowers)
        save_frame(args.output, f"{i:06d}", bgr, depth, intr, camera_to_world, labels,
                   stamp=float(i), extra={"source": "render_scene", "noise": bool(args.noise)})
    write_dataset_yaml(args.output)
    print(f"Wrote {args.frames} frames to {args.output}")


if __name__ == "__main__":
    main()
