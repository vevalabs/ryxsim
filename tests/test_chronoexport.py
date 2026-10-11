import json
import os

import numpy as np

from ryxsim.roads.pipeline import generate
from ryxsim.config import Config


def read_obj(path):
    v, f = [], []
    with open(path) as fh:
        for line in fh:
            if line.startswith("v "):
                v.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                f.append([int(x.split("/")[0]) for x in line.split()[1:4]])
    return np.array(v), np.array(f)


def test_chrono_export(tmp_path):
    cfg = Config().updated(seed=3, terrain_size=1800.0, terrain_countryside_ruggedness=0.5, settlements_n_villages=2,
                             settlements_n_hamlets=3, settlements_n_farms=3,
                             export_previews=False, export_chrono=True)
    rep = generate(cfg, str(tmp_path), log=lambda *a: None)
    d = rep["files"]["chrono"]
    with open(os.path.join(d, "scene.json")) as fh:
        scene = json.load(fh)
    files = {m["file"] for m in scene["meshes"]}
    assert {"terrain_grass.obj", "road_asphalt.obj", "road_marking.obj"} <= files
    for name in files | {scene["collision"], scene["ground"]}:
        v, f = read_obj(os.path.join(d, name))
        assert len(v) and len(f), name
        assert f.min() >= 1 and f.max() <= len(v), name
    # road surface faces point up (CCW seen from above)
    v, f = read_obj(os.path.join(d, scene["collision"]))
    n = np.cross(v[f[:, 1] - 1] - v[f[:, 0] - 1], v[f[:, 2] - 1] - v[f[:, 0] - 1])
    assert np.mean(n[:, 2] > 0) > 0.999
    # every path (and its spawn point) lies on the road surface mesh (0.5 m above it) inside the tile
    assert scene["paths"] and scene["paths"][0]["class"] == "main"
    for p in scene["paths"]:
        pts = np.loadtxt(os.path.join(d, p["file"]), skiprows=1)
        assert pts.shape[1] == 3 and len(pts) >= 5
        assert np.all((pts[:, :2] >= -50) & (pts[:, :2] <= cfg.terrain.size + 50))
        for q in (pts[0], np.array(p["start"])):
            k = np.argmin(np.hypot(v[:, 0] - q[0], v[:, 1] - q[1]))
            assert abs(q[2] - 0.5 - v[k, 2]) < 0.3


def test_terrain_stays_below_road(tmp_path, monkeypatch):
    import ryxsim.roads.pipeline as pl
    from ryxsim.chrono.roads import ROAD_LIFT
    from ryxsim.chrono.terrain import mesh_height
    from ryxsim.roads.conform import flatten_under_roads, surface_z

    cap = {}

    def grab(d, tag, terrain, roads, conn):
        cap.update(terrain=terrain, roads=roads + conn)
        return d
    monkeypatch.setattr(pl, "write_chrono", grab)
    cfg = Config().updated(seed=3, terrain_size=1800.0, terrain_countryside_ruggedness=0.5, settlements_n_villages=2,
                             settlements_n_hamlets=3, settlements_n_farms=3,
                             export_previews=False, export_chrono=True)
    generate(cfg, str(tmp_path), log=lambda *a: None)
    T, roads = cap["terrain"], cap["roads"]

    def worst(h):
        d = []
        for r in roads:
            s = r.ref.sample(0.5)
            s = s[~r.in_spans(s, [(a - 5, b + 5) for a, b in r.bridges + r.tunnels])]
            left, right = r.extents(s)
            for f in np.linspace(-1, 1, 11):
                t = np.where(f >= 0, f * left, f * right)
                x, y = r.ref.offset_xy(s, t)
                d.append(mesh_height(h, T.cell, x, y) - (surface_z(r, s, t) + ROAD_LIFT))
        return np.concatenate(d)

    assert worst(T.h).max() > 0.1                      # the raw grid does poke through the road
    d = worst(flatten_under_roads(T, roads))
    assert d.max() < 0.0                               # terrain never rises through the rendered road
