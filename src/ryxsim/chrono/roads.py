"""Roads, markings, furniture and lane paths as Chrono meshes, and the Chrono folder of a full scene."""
from __future__ import annotations

import os

import numpy as np
import shapely

from ..roads.conform import flatten_under_roads, road_footprint, runs, surface_z
from ..roads.furniture import rail_t
from .mesh import MeshBuilder, write_scene
from .terrain import add_terrain, grid_mesh

ROAD_LIFT = 0.05          # road mesh above the conformed terrain (avoids z-fighting)
MARK_LIFT = 0.02          # markings above the road mesh
DASH, GAP = 4.0, 8.0      # broken line pattern [m] (DE rural roads)
DOUBLE_SEP = 0.09         # half spacing of compound lines ("solid broken")
STEP = 1.0                # road sampling step [m]
START_S = 10.0            # vehicle spawn station on a path [m]
LANE_MATERIAL = {"driving": "road_asphalt", "shoulder": "road_shoulder", "border": "road_border"}


def tunnel_footprints(roads, step=2.0, margin=1.0):
    polys = [road_footprint(r, np.linspace(a, b, max(2, int((b - a) / step) + 1)), margin)
             for r in roads for a, b in r.tunnels]
    return shapely.union_all(polys) if polys else None


def terrain_mesh(terrain, roads, conn=()):
    """(vertices, triangles, keep) of the terrain grid pushed below the roads; `keep` is False on the
    triangles inside tunnel footprints (see terrain.grid_mesh)."""
    return grid_mesh(terrain, flatten_under_roads(terrain, list(roads) + list(conn)), tunnel_footprints(roads))


def strip(x_l, y_l, z_l, x_r, y_r, z_r):
    """Quad strip between a left and a right polyline (left = larger t), normals up."""
    n = len(x_l)
    v = np.concatenate([np.stack([x_l, y_l, z_l], 1), np.stack([x_r, y_r, z_r], 1)])
    i = np.arange(n - 1)
    L, R = i, i + n
    f = np.concatenate([np.stack([R, R + 1, L], 1), np.stack([L, R + 1, L + 1], 1)])
    return v, f


def road_strip(r, s, t_left, t_right, lift):
    xl, yl = r.ref.offset_xy(s, t_left)
    xr, yr = r.ref.offset_xy(s, t_right)
    return strip(xl, yl, surface_z(r, s, t_left) + lift, xr, yr, surface_z(r, s, t_right) + lift)


def mark_kind(marks, ds):
    kind = np.full(ds.shape, "none", dtype=object)
    for m in sorted(marks, key=lambda m: m["sOffset"]):
        kind[ds >= m["sOffset"] - 1e-9] = m["type"]
    return kind


def add_marks(mb, r, s, ds, t_line, marks):
    kind = mark_kind(marks, ds)
    widths = {m["type"]: m.get("width", 0.12) for m in marks}
    dash_on = (s % (DASH + GAP)) < DASH
    for k in sorted(set(kind) - {"none"}):          # sorted: set order changes with the string hash seed
        parts = k.split()
        offs = [0.0] if len(parts) == 1 else [DOUBLE_SEP, -DOUBLE_SEP]
        hw = 0.5 * widths.get(k, 0.12)
        for comp, off in zip(parts, offs):
            m = kind == k
            if comp == "broken":
                m &= dash_on
            elif comp != "solid":
                continue
            for i, j in runs(m):
                if j > i:
                    ss, tt = s[i:j + 1], t_line[i:j + 1] + off
                    mb.add("road_marking", *road_strip(r, ss, tt + hw, tt - hw, ROAD_LIFT + MARK_LIFT))


def add_road(mb, r):
    L = r.length
    for k, sec in enumerate(r.sections):
        b = r.sections[k + 1].s if k + 1 < len(r.sections) else L
        if b - sec.s < 1e-3:
            continue
        s = np.linspace(sec.s, b, max(2, int(np.ceil((b - sec.s) / STEP)) + 1))
        ds = s - sec.s
        add_marks(mb, r, s, ds, np.zeros_like(s), sec.center_marks)
        for sign, lanes in ((1, sec.left), (-1, sec.right)):
            inner = np.zeros_like(s)
            for ln in lanes:
                outer = inner + sign * ln.width(ds)
                mat = LANE_MATERIAL.get(ln.type, "road_asphalt")
                tl, tr = (outer, inner) if sign > 0 else (inner, outer)
                mb.add(mat, *road_strip(r, s, tl, tr, ROAD_LIFT))
                add_marks(mb, r, s, ds, outer, ln.marks)
                inner = outer


# -------------------------------------------------------------------------------------- furniture

def prism(x, y, z0, z1, r0, r1, n=8):
    """Frustum (r1 = 0 gives a cone) around a vertical axis, with a bottom cap."""
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring0 = np.stack([x + r0 * np.cos(a), y + r0 * np.sin(a), np.full(n, z0)], 1)
    i = np.arange(n)
    j = (i + 1) % n
    if r1 <= 0:
        v = np.vstack([ring0, [[x, y, z1]], [[x, y, z0]]])
        f = np.concatenate([np.stack([i, j, np.full(n, n)], 1), np.stack([j, i, np.full(n, n + 1)], 1)])
    else:
        ring1 = np.stack([x + r1 * np.cos(a), y + r1 * np.sin(a), np.full(n, z1)], 1)
        v = np.vstack([ring0, ring1])
        f = np.concatenate([np.stack([i, j, j + n], 1), np.stack([i, j + n, i + n], 1)])
    return v, f


def box(x, y, z0, z1, hx, hy, hdg):
    c, s = np.cos(hdg), np.sin(hdg)
    lx = np.array([-hx, hx, hx, -hx])
    ly = np.array([-hy, -hy, hy, hy])
    px, py = x + lx * c - ly * s, y + lx * s + ly * c
    v = np.concatenate([np.stack([px, py, np.full(4, z0)], 1), np.stack([px, py, np.full(4, z1)], 1)])
    f = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
                  [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]])
    return v, f


def add_guardrail(mb, r, o):
    s = np.linspace(o["s"], min(o["s"] + o["length"], r.length), max(2, int(o["length"] / 2.0) + 1))
    t = rail_t(o, s)
    x, y = r.ref.offset_xy(s, t)
    zg = surface_z(r, s, t) + ROAD_LIFT
    top = o.get("height", 0.75)
    v, f = strip(x, y, zg + top, x, y, zg + top - 0.3)        # w-beam as a vertical band, both faces
    mb.add("guardrail", v, f)
    mb.add("guardrail", v, f[:, ::-1])
    _, _, hd = r.ref.eval(s)
    for k in range(0, len(s), 2):                              # posts every 4 m
        mb.add("post", *box(x[k], y[k], zg[k] - 0.3, zg[k] + top - 0.05, 0.05, 0.05, hd[k]))


def add_delineators(mb, r, o):
    s, t = np.array([o["s"]]), np.array([o["t"]])
    x, y = r.ref.offset_xy(s, t)
    z = surface_z(r, s, t) + ROAD_LIFT
    _, _, hd = r.ref.eval(s)
    for k in range(len(s)):
        mb.add("post", *box(x[k], y[k], z[k] - 0.2, z[k] + o.get("height", 1.0), 0.06, 0.06, hd[k]))


def add_tree(mb, r, o):
    x, y = r.ref.offset_xy(np.array([o["s"]]), np.array([o["t"]]))
    x, y = float(x[0]), float(y[0])
    z = float(r.elev.eval(o["s"])) + o.get("zOffset", 0.0)
    H, R = o["height"], o["radius"]
    mb.add("tree_trunk", *prism(x, y, z - 0.5, z + 0.3 * H, 0.25, 0.18, 6))
    mb.add("tree_crown", *prism(x, y, z + 0.2 * H, z + H, R, 0.0, 8))


def add_furniture(mb, roads):
    for r in roads:
        for o in r.objects:
            {"barrier": add_guardrail, "delineator": add_delineators, "tree": add_tree}.get(
                o["kind"], lambda *a: None)(mb, r, o)


# ------------------------------------------------------------------------------------------ paths

def lane_path(r, step=2.0, lift=0.5):
    """Right-lane (RHT) centreline in +s direction."""
    s = r.ref.sample(step)
    t = np.empty_like(s)
    starts = np.array([sec.s for sec in r.sections])
    idx = np.clip(np.searchsorted(starts, s, side="right") - 1, 0, len(starts) - 1)
    for i in np.unique(idx):
        m = idx == i
        sec = r.sections[i]
        t[m] = -0.5 * sec.right[0].width(s[m] - sec.s)
    x, y = r.ref.offset_xy(s, t)
    return s, np.stack([x, y, surface_z(r, s, t) + ROAD_LIFT + lift], 1)


def write_path(path, pts):
    with open(path, "w") as fh:
        fh.write(f"{len(pts)} 3\n")
        np.savetxt(fh, pts, fmt="%.4f")


# ------------------------------------------------------------------------------------------ entry

def write_chrono(d, tag, terrain, roads, conn):
    """Write the Chrono scene `tag` into directory `d` and return its path."""
    os.makedirs(os.path.join(d, "paths"), exist_ok=True)
    mb = MeshBuilder()
    add_terrain(mb, terrain, terrain_mesh(terrain, roads, conn))
    for r in roads + conn:
        add_road(mb, r)
    add_furniture(mb, roads)

    paths = []
    for r in roads:
        s, pts = lane_path(r)
        if len(pts) < 5:
            continue
        name = f"paths/road_{r.id}.txt"
        write_path(os.path.join(d, name), pts)
        # spawn a few metres in: roads ending at the tile edge have no surface behind s = 0
        i0 = int(np.searchsorted(s, min(START_S, 0.25 * r.length)))
        _, _, h = r.ref.eval(s[i0:i0 + 1])
        paths.append({"road": r.id, "name": r.name, "class": r.cls.name, "length": round(r.length, 1),
                      "file": name, "start": [round(float(v), 4) for v in pts[i0]], "heading": float(h[0])})
    paths.sort(key=lambda p: ({"main": 0, "secondary": 1}.get(p["class"], 2), -p["length"]))
    return write_scene(d, tag, terrain, mb, paths)
