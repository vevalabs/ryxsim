"""Roads, markings, furniture and lane paths as Chrono meshes, and the Chrono folder of a full scene."""
from __future__ import annotations

import os
from dataclasses import replace

import numpy as np
import shapely
from scipy.spatial import cKDTree

from ..roads.conform import flatten_under_roads, road_footprint, runs, surface_z
from ..roads.furniture import PavedIndex, rail_t
from .mesh import MeshBuilder, write_scene
from .terrain import add_terrain, grid_mesh, mesh_height

ROAD_LIFT = 0.05          # road mesh above the conformed terrain (avoids z-fighting)
MARK_LIFT = 0.02          # markings above the road mesh
DASH, GAP = 4.0, 8.0      # broken line pattern [m] (DE rural roads)
DOUBLE_SEP = 0.09         # half spacing of compound lines ("solid broken")
STEP = 1.0                # road sampling step [m]
START_S = 10.0            # vehicle spawn station on a path [m]
LANE_MATERIAL = {"driving": "road_asphalt", "shoulder": "road_shoulder", "border": "road_border"}
TUNNEL_WALL = 0.5         # walkway between the road edge and the tunnel wall [m]
TUNNEL_SPRING = 3.0       # vertical wall up to the vault [m]
TUNNEL_CROWN = 7.0        # crown of the vault above the road [m]
TUNNEL_COVER = 1.0        # hill kept over the crown (raised where it is thinner) [m]
TUNNEL_ARCH = 12          # vault segments
PORTAL_WING = 8.0         # headwall beyond the tunnel walls [m]
PORTAL_CELLS = 2.5        # hill opened behind each portal, where flatten_under_roads pulls it to the road [cells]
DECK_CLEARANCE = 1.0      # road this high above the terrain mesh gets a bridge deck [m]
DECK_DEPTH = 1.2          # deck below the road surface [m]
PIER_CLEARANCE = 3.0      # ... and this high, piers [m]
PIER_SPACING = 30.0       # [m]
PIER_LENGTH = 1.5         # pier along the road [m]
PIER_WIDTH = 0.6          # pier across the road, share of the paved width
PIER_ROAD_MARGIN = 1.5    # no pier this close to another road's pavement [m]


def tunnel_stations(a, b):
    return np.linspace(a, b, max(2, int(np.ceil((b - a) / STEP)) + 1))


def tunnel_lining(r, s):
    """(t, z) of the tunnel lining at stations s, each (len(s), n): from the right road edge over the walkway,
    up the wall, over the vault and down to the left road edge. Points 1 to n - 2 are the wall and vault."""
    left, right = r.extents(s)
    tl, tr = left + TUNNEL_WALL, -(right + TUNNEL_WALL)
    zl, zr = surface_z(r, s, tl) + ROAD_LIFT, surface_z(r, s, tr) + ROAD_LIFT
    spring = np.maximum(zl, zr) + TUNNEL_SPRING
    crown = r.elev.eval(s) + TUNNEL_CROWN
    a = np.linspace(0.0, np.pi, TUNNEL_ARCH + 1)
    tc, hw = 0.5 * (tl + tr), 0.5 * (tl - tr)
    t_arch = tc[:, None] - hw[:, None] * np.cos(a)
    z_arch = spring[:, None] + (crown - spring)[:, None] * np.sin(a)
    t = np.column_stack([-right, tr, t_arch, tl, left])
    z = np.column_stack([surface_z(r, s, -right) + ROAD_LIFT, zr, z_arch, zl, surface_z(r, s, left) + ROAD_LIFT])
    return t, z


def over_tunnels(terrain, verts, tri, roads):
    """(triangles over a tunnel lining, nearest tunnel station of their centroids, of their vertices, stations);
    a station is (x, y, crown + TUNNEL_COVER, within PORTAL_CELLS of a portal, ...). Triangles centred outside
    the portals are left out."""
    S, polys = [], []
    for r in roads:
        for a, b in r.tunnels:
            s = tunnel_stations(a, b)
            x, y, hd = r.ref.eval(s)
            portal = np.minimum(s - a, b - s) < PORTAL_CELLS * terrain.cell
            end = np.zeros_like(s)
            end[[0, -1]] = -1.0, 1.0                                 # outward direction along s at the portals
            S.append(np.stack([x, y, r.elev.eval(s) + TUNNEL_CROWN + TUNNEL_COVER, portal,
                               np.max(r.extents(s), 0), hd, end], 1))
            polys.append(road_footprint(r, s, TUNNEL_WALL + 0.5))
    if not S:
        return None
    S = np.vstack(S)
    tree = cKDTree(S[:, :2])
    cen = verts[tri].mean(1)
    reach = S[:, 4].max() + TUNNEL_WALL + 0.5 + terrain.cell
    cand = np.flatnonzero(np.isfinite(tree.query(cen[:, :2], distance_upper_bound=reach)[0]))
    cand = cand[shapely.intersects(shapely.polygons(verts[tri[cand]][:, :, :2]), shapely.union_all(polys))]
    k = tree.query(cen[cand, :2])[1]
    along = (cen[cand, 0] - S[k, 0]) * np.cos(S[k, 5]) + (cen[cand, 1] - S[k, 1]) * np.sin(S[k, 5])
    inside = along * S[k, 6] <= 0
    cand, k = cand[inside], k[inside]
    vid = np.unique(tri[cand])
    return cand, k, (vid, tree.query(verts[vid, :2])[1]), S


def tunnel_hill(terrain, roads):
    """Terrain heights raised to TUNNEL_COVER over the crown of every tunnel, except near the portals."""
    h = terrain.h.astype(np.float64).copy()
    verts, tri, _ = grid_mesh(terrain, h)
    over = over_tunnels(terrain, verts, tri, roads)
    if over is None:
        return h
    _, _, (vid, k), S = over
    vid, k = vid[S[k, 3] == 0], k[S[k, 3] == 0]
    flat = h.ravel()
    flat[vid] = np.maximum(flat[vid], S[k, 2])
    return flat.reshape(h.shape)


def terrain_mesh(terrain, roads, conn=(), hill=None):
    """(vertices, triangles, keep) of the terrain grid (heights `hill`, default tunnel_hill) pushed below the
    roads; `keep` is False on the triangles over the tunnel portals (closed by add_tunnels)."""
    hill = tunnel_hill(terrain, roads) if hill is None else hill
    verts, tri, keep = grid_mesh(terrain, flatten_under_roads(replace(terrain, h=hill), list(roads) + list(conn)))
    over = over_tunnels(terrain, verts, tri, roads)
    if over is not None:
        cand, k, _, S = over
        keep[cand[S[k, 3] > 0]] = False
    return verts, tri, keep


def add_tunnels(mb, terrain, hill, roads):
    """Lining of every tunnel (both faces) and at each portal a headwall and a lid over the opened hill up to
    the hill heights `hill` (tunnel_hill)."""
    cut = PORTAL_CELLS * terrain.cell + terrain.cell
    for r in roads:
        for a, b in r.tunnels:
            s = tunnel_stations(a, b)
            t, z = tunnel_lining(r, s)
            add_grid(mb, r, s, t, z)
            for s0, s1 in ((a, min(a + cut, b)), (b, max(b - cut, a))):
                add_portal(mb, terrain, hill, r, s0, s1)


def add_grid(mb, r, s, t, z, mat="tunnel"):
    """Both faces of the surface through the points (s, t, z), each (len(s), n), z absolute."""
    ns, n = t.shape
    x, y = r.ref.offset_xy(np.repeat(s, n), t.ravel())
    v = np.stack([x, y, z.ravel()], 1)
    i, k = np.meshgrid(np.arange(ns - 1), np.arange(n - 1), indexing="ij")
    q0, q1 = (i * n + k).ravel(), (i * n + k + 1).ravel()
    f = np.concatenate([np.stack([q0, q1 + n, q1], 1), np.stack([q0, q0 + n, q1 + n], 1)])
    mb.add(mat, v, f)
    mb.add(mat, v, f[:, ::-1])


def add_portal(mb, terrain, hill, r, s0, s1):
    """Headwall at station s0 around the lining, and a lid from its top back to s1, resting on the hill."""
    t, z = (q[0, 1:-1] for q in tunnel_lining(r, np.array([s0])))
    tc, hw = 0.5 * (t[0] + t[-1]), 0.5 * (t[-1] - t[0])
    to = tc + (t - tc) * (hw + PORTAL_WING) / hw              # lining points pushed out to the wings
    ss = np.linspace(s0, s1, max(2, int(abs(s1 - s0) / 2.0) + 1))
    S, T = np.meshgrid(ss, to[1:-1], indexing="ij")
    x, y = r.ref.offset_xy(S.ravel(), T.ravel())
    top = float(r.elev.eval(s0)) + TUNNEL_CROWN + 1.0
    lid = np.maximum(mesh_height(hill, terrain.cell, x, y).reshape(S.shape) + 0.3, top)
    add_grid(mb, r, ss, T, lid)
    xf, yf = r.ref.offset_xy(np.full(2, s0), to[[0, -1]])
    foot = np.minimum(z[[0, -1]], mesh_height(hill, terrain.cell, xf, yf)) - 1.0   # wings into the ground
    zo = np.concatenate([foot[:1], lid[0], foot[1:]])
    add_grid(mb, r, np.full(2, s0), np.stack([t, to]), np.stack([z, zo]))


def add_viaducts(mb, terrain, h, roads, paved):
    """Bridge deck under every stretch of road more than DECK_CLEARANCE above the terrain mesh (heights `h`),
    and piers every PIER_SPACING where it is more than PIER_CLEARANCE above, except where a pier would stand
    on another road (`paved`, a furniture.PavedIndex)."""
    for r in roads:
        s = r.ref.sample(STEP)
        x, y, _ = r.ref.eval(s)
        clear = r.elev.eval(s) - mesh_height(h, terrain.cell, x, y)
        for i, j in runs(clear > DECK_CLEARANCE):
            if j - i < 2:
                continue
            ss = s[i:j + 1]
            left, right = r.extents(ss)
            zl, zr = surface_z(r, ss, left) + ROAD_LIFT, surface_z(r, ss, -right) + ROAD_LIFT
            tt = np.stack([left, left, -right, -right], 1)
            zz = np.stack([zl, zl - DECK_DEPTH, zr - DECK_DEPTH, zr], 1)
            add_grid(mb, r, ss, tt, zz, "bridge")
            for k in (0, -1):                                    # end caps
                xc, yc = r.ref.offset_xy(np.full(4, ss[k]), tt[k])
                v = np.stack([xc, yc, zz[k]], 1)
                f = np.array([[0, 1, 2], [0, 2, 3]])
                mb.add("bridge", v, f)
                mb.add("bridge", v, f[:, ::-1])
            add_piers(mb, terrain, h, r, ss, clear[i:j + 1], paved)


def add_piers(mb, terrain, h, r, s, clear, paved):
    n = int((s[-1] - s[0]) // PIER_SPACING)
    for sp in s[0] + (np.arange(n) + 0.5) * (s[-1] - s[0]) / max(n, 1):
        if np.interp(sp, s, clear) <= PIER_CLEARANCE:
            continue
        left, right = (float(v[0]) for v in r.extents(np.array([sp]), paved_only=True))
        tc, hy = 0.5 * (left - right), 0.5 * PIER_WIDTH * (left + right)
        hd = float(r.ref.eval(np.array([sp]))[2][0])
        xc, yc = (float(v[0]) for v in r.ref.offset_xy(np.array([sp]), np.array([tc])))
        c, sn = np.cos(hd), np.sin(hd)
        lx = np.array([-1, 1, 1, -1]) * 0.5 * PIER_LENGTH
        ly = np.array([-1, -1, 1, 1]) * hy
        px, py = xc + lx * c - ly * sn, yc + lx * sn + ly * c
        if paved.covered(np.append(px, xc), np.append(py, yc), exclude=r.id, margin=PIER_ROAD_MARGIN)[0].any():
            continue                                             # a road under the bridge
        tl, tr = tc + hy, tc - hy
        top = min(surface_z(r, sp, tl), surface_z(r, sp, tr)) + ROAD_LIFT - DECK_DEPTH + 0.1
        foot = float(mesh_height(h, terrain.cell, px, py).min()) - 1.0
        mb.add("bridge", *box(xc, yc, foot, float(top), 0.5 * PIER_LENGTH, hy, hd))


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
    """Right-lane (RHT) centreline in +s direction: the outer lane where there are two each way, moving over
    as it opens over the taper; a climbing lane is left to slow traffic."""
    s = r.ref.sample(step)
    t = np.empty_like(s)
    starts = np.array([sec.s for sec in r.sections])
    idx = np.clip(np.searchsorted(starts, s, side="right") - 1, 0, len(starts) - 1)
    for i in np.unique(idx):
        m = idx == i
        sec = r.sections[i]
        ds = s[m] - sec.s
        lanes = [ln for ln in sec.right if ln.type == "driving" and ln.role != "climbing"]
        w_in = lanes[0].width(ds)
        t[m] = -0.5 * w_in
        if len(lanes) > 1:
            w_out = lanes[1].width(ds)
            f = np.clip(w_out / r.cls.lane_width, 0.0, 1.0)
            t[m] = (1.0 - f) * t[m] - f * (w_in + 0.5 * w_out)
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
    hill = tunnel_hill(terrain, roads)
    mesh = terrain_mesh(terrain, roads, conn, hill)
    add_terrain(mb, terrain, mesh)
    add_tunnels(mb, terrain, hill, roads)
    add_viaducts(mb, terrain, mesh[0][:, 2].reshape(terrain.h.shape), roads + conn, PavedIndex(roads + conn))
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
