"""Materials, the per-material mesh accumulator, the OBJ writer and the scene.json of a Chrono folder."""
from __future__ import annotations

import json
import os

import numpy as np


MATERIALS = {
    "terrain_grass": (0.55, 0.68, 0.35), "terrain_forest": (0.20, 0.38, 0.18), "terrain_rock": (0.55, 0.53, 0.50),
    "terrain_water": (0.2, 0.4, 0.75),
    "road_asphalt": (0.22, 0.22, 0.24), "road_shoulder": (0.38, 0.37, 0.36), "road_border": (0.45, 0.42, 0.35),
    "road_marking": (0.95, 0.95, 0.95),
    "guardrail": (0.75, 0.77, 0.80), "post": (0.92, 0.92, 0.92),
    "tree_trunk": (0.35, 0.25, 0.15), "tree_crown": (0.16, 0.34, 0.14),
    "tunnel": (0.62, 0.61, 0.58), "bridge": (0.66, 0.65, 0.62),
}
ROAD_MATERIALS = ["road_asphalt", "road_shoulder", "road_border"]


class MeshBuilder:
    """Accumulates triangle soups per material and writes them as OBJ with vertex normals."""

    def __init__(self):
        self.parts = {}

    def add(self, mat, verts, faces):
        if len(faces):
            self.parts.setdefault(mat, []).append((np.asarray(verts, float), np.asarray(faces, np.int64)))

    def merged(self, mat):
        vs, fs, n = [], [], 0
        for v, f in self.parts.get(mat, []):
            vs.append(v)
            fs.append(f + n)
            n += len(v)
        return np.vstack(vs), np.vstack(fs)

    def write(self, path, mats):
        mats = [m for m in mats if m in self.parts]
        if not mats:
            return False
        vs, fs, n = [], [], 0
        for m in mats:
            v, f = self.merged(m)
            vs.append(v)
            fs.append(f + n)
            n += len(v)
        write_obj(path, np.vstack(vs), np.vstack(fs))
        return True


def vertex_normals(v, f):
    fn = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])   # area weighted
    vn = np.zeros_like(v)
    for k in range(3):
        np.add.at(vn, f[:, k], fn)
    ln = np.linalg.norm(vn, axis=1, keepdims=True)
    vn = np.where(ln > 1e-12, vn / np.maximum(ln, 1e-12), [0.0, 0.0, 1.0])
    return vn


def write_obj(path, v, f):
    vn = vertex_normals(v, f)
    with open(path, "w") as fh:
        fh.write("# ryxsim chrono export, xodr inertial frame (z up)\n")
        np.savetxt(fh, v, fmt="v %.4f %.4f %.4f")
        np.savetxt(fh, vn, fmt="vn %.4f %.4f %.4f")
        f1 = f + 1
        np.savetxt(fh, np.repeat(f1, 2, axis=1), fmt="f %d//%d %d//%d %d//%d")


def write_scene(d, tag, terrain, mb: MeshBuilder, paths) -> str:
    """Write the meshes of `mb` (one OBJ per material, ground.obj = road + tunnels + bridges + terrain,
    road_surface.obj = the collision mesh, or ground.obj without roads) and scene.json with `paths` into `d`;
    returns `d`."""
    os.makedirs(os.path.join(d, "paths"), exist_ok=True)
    meshes = []
    for mat, rgb in MATERIALS.items():
        if mb.write(os.path.join(d, mat + ".obj"), [mat]):
            meshes.append({"file": mat + ".obj", "color": [round(float(c), 3) for c in rgb]})
    # road + terrain in one mesh: one ray cast per tire query instead of one per patch
    ground = "ground.obj"
    solid = ROAD_MATERIALS + ["tunnel", "bridge"] + [m for m in MATERIALS if m.startswith("terrain_")]
    mb.write(os.path.join(d, ground), solid)
    collision = "road_surface.obj"
    if not mb.write(os.path.join(d, collision), ROAD_MATERIALS):    # terrain-only export (terraform)
        collision = ground
    scene = {"tag": tag, "frame": "OpenDRIVE inertial (x east, y north, z up)",
             "extent": [float(terrain.cell * (terrain.h.shape[1] - 1)), float(terrain.cell * (terrain.h.shape[0] - 1))],
             "collision": collision, "ground": ground, "meshes": meshes, "paths": paths}
    with open(os.path.join(d, "scene.json"), "w") as fh:
        json.dump(scene, fh, indent=1)
    return d
