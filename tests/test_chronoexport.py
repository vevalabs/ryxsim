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


def test_viaduct_piers_keep_off_the_road_below():
    from types import SimpleNamespace
    from ryxsim.chrono.mesh import MeshBuilder
    from ryxsim.chrono.roads import DECK_DEPTH, PIER_ROAD_MARGIN, ROAD_LIFT, add_viaducts
    from ryxsim.config import MAIN
    from ryxsim.roads.crosssection import build_lane_sections
    from ryxsim.roads.furniture import PavedIndex
    from ryxsim.roads.geometry import Line, ReferenceLine
    from ryxsim.roads.model import Poly3Profile, Road

    def road(rid, x, y, hdg, z):
        ref, elev = ReferenceLine([Line(0.0, x, y, hdg, 400.0)]), Poly3Profile([(0.0, z, 0.0, 0.0, 0.0)])
        return Road(rid, f"r{rid}", MAIN, ref, elev, sections=build_lane_sections(ref, elev, MAIN)[0])

    # flat ground; road 1 runs 8 m up along y = 250 over road 2 on the ground along x = 250
    over, under = road(1, 50.0, 250.0, 0.0, 8.0), road(2, 250.0, 50.0, np.pi / 2, 0.0)
    terrain, h = SimpleNamespace(cell=5.0), np.zeros((101, 101))
    mb = MeshBuilder()
    add_viaducts(mb, terrain, h, [over, under], PavedIndex([over, under]))
    piers = [v for v, f in mb.parts["bridge"] if len(v) == 8]           # boxes; the deck is one grid
    assert len(piers) >= 10
    hw = float(under.extents(np.array([0.0]), paved_only=True)[0][0])
    for v in piers:
        assert np.all(np.abs(v[:, 0] - 250.0) > hw + PIER_ROAD_MARGIN - 1e-6)   # off road 2's pavement
        assert v[:, 2].min() < 0.0 and v[:, 2].max() > 8.0 + ROAD_LIFT - DECK_DEPTH  # ground into the deck
    # 13 piers fit 30 m apart; the one at x = 250 stands on road 2 and is left out
    assert len(piers) == 12
    # only the raised road gets a deck
    deck = [v for v, f in mb.parts["bridge"] if len(v) > 8]
    assert deck and all(v[:, 1].min() > 200.0 for v in deck)
