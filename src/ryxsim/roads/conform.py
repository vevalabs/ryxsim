"""Stage 7 - structures and terrain conformance (cut / fill)."""
from __future__ import annotations

import math
from dataclasses import replace
from typing import List

import numpy as np
import shapely
from scipy.spatial import cKDTree
from shapely.geometry import Polygon

from .model import Junction, Road

CUT_SLOPE = 1.5      # horizontal : vertical
FILL_SLOPE = 2.0
BRIDGE_FILL = 9.0    # fills higher than this become viaducts
FLATTEN_CLEARANCE = 0.10  # flatten_under_roads keeps the terrain this far below the road surface [m]


def mask_to_spans(s, mask, pad, min_len, L):
    spans, i = [], 0
    while i < len(s):
        if mask[i]:
            j = i
            while j + 1 < len(s) and mask[j + 1]:
                j += 1
            a, b = max(1.0, s[i] - pad), min(L - 1.0, s[j] + pad)
            if b - a >= min_len:
                if spans and a <= spans[-1][1]:
                    spans[-1] = (spans[-1][0], b)
                else:
                    spans.append((a, b))
            i = j + 1
        else:
            i += 1
    return spans


def merge_spans(spans):
    """Sorted spans with the overlapping ones joined."""
    out = []
    for a, b in sorted(spans):
        if out and a <= out[-1][1]:
            out[-1] = (out[-1][0], max(out[-1][1], b))
        else:
            out.append((a, b))
    return out


def detect_structures(road: Road, prof, cfg):
    s, g = prof.ground_s, prof.ground_z
    z = road.elev.eval(s)
    road.bridges = mask_to_spans(s, prof.water_mask | (z - g > BRIDGE_FILL), 8.0, 12.0, road.length)
    # a tunnel starts where the cut passes tunnel_cut_depth and runs on while the road stays under the ground
    cut, under = g - z, (g - z) > cfg.design.tunnel_portal_depth
    tunnel = np.zeros(len(s), bool)
    for i, j in runs(under):
        if np.any(cut[i:j + 1] > cfg.design.tunnel_cut_depth):
            tunnel[i:j + 1] = True
    road.tunnels = mask_to_spans(s, tunnel, 5.0, 60.0, road.length)


def keep_structure_budget(roads: List[Road], profiles, required, cfg):
    """Drop the bridges and tunnels that are needed least until their length fits in design.structure_budget
    of the road length. `required` holds each road's bridge spans over water and roads: they always stay, and
    a longer bridge around one is cut back to it when dropped. Need is the highest fill over BRIDGE_FILL, or
    the deepest cut over design.tunnel_cut_depth, outside the required spans."""
    budget = cfg.design.structure_budget * sum(r.length for r in roads)
    cands = []
    for r in roads:
        prof = profiles[r.id]
        s, g = prof.ground_s, prof.ground_z
        z = r.elev.eval(s)
        for kind, spans in (("bridges", r.bridges), ("tunnels", r.tunnels)):
            for a, b in spans:
                keep = [(max(a, c), min(b, d)) for c, d in required[r.id] if a < d and c < b] \
                    if kind == "bridges" else []
                extra = (b - a) - sum(d - c for c, d in keep)
                if extra <= 1e-6:
                    continue
                m = (s >= a) & (s <= b) & ~r.in_spans(s, keep)
                need = (np.max(z[m] - g[m]) / BRIDGE_FILL if kind == "bridges"
                        else np.max(g[m] - z[m]) / cfg.design.tunnel_cut_depth) if m.any() else 0.0
                cands.append((-float(need), r.id, kind, a, b, extra, keep))
    cut = {}
    for need, rid, kind, a, b, extra, keep in sorted(cands, key=lambda c: c[:5]):
        if extra <= budget:
            budget -= extra
        else:
            cut[(rid, kind, a, b)] = keep
    for r in roads:
        r.bridges = merge_spans([q for a, b in r.bridges for q in cut.get((r.id, "bridges", a, b), [(a, b)])])
        r.tunnels = [(a, b) for a, b in r.tunnels if (r.id, "tunnels", a, b) not in cut]


def road_samples(road: Road, step: float = 1.0):
    s = road.ref.sample(step)
    x, y, h = road.ref.eval(s)
    z = road.elev.eval(s)
    roll = road.superelev.eval(s) if road.superelev is not None else np.zeros_like(s)
    left, right = road.extents(s)
    struct = road.in_spans(s, road.bridges + road.tunnels)
    return s, x, y, h, z, roll, left, right, struct


def surface_z(road: Road, s, t):
    roll = road.superelev.eval(s) if road.superelev is not None else 0.0
    return road.elev.eval(s) + np.asarray(t) * np.tan(roll)


def _bbox(terrain, xmin, xmax, ymin, ymax):
    c = terrain.cell
    ny, nx = terrain.h.shape
    j0, j1 = max(0, int(xmin / c)), min(nx - 1, int(math.ceil(xmax / c)))
    i0, i1 = max(0, int(ymin / c)), min(ny - 1, int(math.ceil(ymax / c)))
    jj, ii = np.meshgrid(np.arange(j0, j1 + 1), np.arange(i0, i1 + 1))
    return ii.ravel(), jj.ravel()


def conform_terrain(terrain, roads: List[Road], junctions: List[Junction], cfg):
    """Copy of the terrain clipped between the fill slope and the cut slope of every road.

    clip(h, z_edge - d/FILL, z_edge + d/CUT) is exact inside the corridor (d = 0)
    and blends out where the side slopes daylight into the original ground.
    """
    H = terrain.original.copy()
    c = terrain.cell
    rj = cfg.design.junction_radius
    for J in junctions:
        reach = rj + 6.0 + 45.0
        ii, jj = _bbox(terrain, J.x - reach, J.x + reach, J.y - reach, J.y + reach)
        d = np.maximum(0.0, np.hypot(jj * c - J.x, ii * c - J.y) - (rj + 6.0))
        m = d < 45.0
        ii, jj, d = ii[m], jj[m], d[m]
        H[ii, jj] = np.clip(H[ii, jj], J.z - d / FILL_SLOPE, J.z + d / CUT_SLOPE)
    order = sorted(roads, key=lambda r: (r.is_connecting, r.cls.priority))
    for r in order:
        s, x, y, hd, z, roll, left, right, struct = road_samples(r)
        reach = float(max(left.max(), right.max())) + 45.0
        ii, jj = _bbox(terrain, x.min() - reach, x.max() + reach, y.min() - reach, y.max() + reach)
        P = np.stack([jj * c, ii * c], 1)
        dist, k = cKDTree(np.stack([x, y], 1)).query(P, distance_upper_bound=reach)
        ok = np.isfinite(dist)
        P, k, ii, jj = P[ok], k[ok], ii[ok], jj[ok]
        dx, dy = P[:, 0] - x[k], P[:, 1] - y[k]
        ch, sh = np.cos(hd[k]), np.sin(hd[k])
        along = dx * ch + dy * sh
        lat = -dx * sh + dy * ch
        edge = np.where(lat >= 0, left[k], right[k])
        dlat = np.maximum(0.0, np.abs(lat) - edge)
        cap = ((k == 0) & (along < 0)) | ((k == len(s) - 1) & (along > 0))
        dout = np.where(cap, np.hypot(dlat, along), dlat)
        tt = np.clip(lat, -right[k], left[k])
        zs = z[k] + tt * np.tan(roll[k])
        keep = ~struct[k]
        cur = H[ii, jj]
        new = np.clip(cur, zs - dout / FILL_SLOPE, zs + dout / CUT_SLOPE)
        H[ii[keep], jj[keep]] = new[keep]
    return replace(terrain, h=H)


def runs(mask):
    """Index ranges [i, j] of consecutive True values."""
    d = np.diff(np.concatenate([[0], mask.astype(np.int8), [0]]))
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1) - 1))


def road_footprint(r, s, margin=0.0):
    left, right = r.extents(s)
    xl, yl = r.ref.offset_xy(s, left + margin)
    xr, yr = r.ref.offset_xy(s, -(right + margin))
    return Polygon(np.concatenate([np.stack([xl, yl], 1), np.stack([xr, yr], 1)[::-1]])).buffer(0)


def flatten_under_roads(terrain, roads, clearance=FLATTEN_CLEARANCE, k=48):
    """Terrain heights with every triangle that overlaps a road pushed below its surface.

    conform_terrain matches the road only at grid vertices; the linear triangles between them
    can rise through the road on crests, curves and banked sections. Each vertex of an overlapping
    triangle is clamped to (surface z at the nearest road station, lateral offset clamped to the
    road edge) - clearance, minimised over the stations within one cell along the road.
    Tunnel spans are skipped (cut out of the mesh instead).
    """
    h = terrain.h.astype(np.float64).copy()
    ny, nx = h.shape
    c = terrain.cell
    S, polys = [], []
    for r in roads:
        s, x, y, hd, z, roll, left, right, _ = road_samples(r, 1.0)
        m = ~r.in_spans(s, r.tunnels)
        if m.sum() < 2:
            continue
        end = np.zeros_like(s)
        for i, j in runs(m):
            end[i] = end[j] = 1.0                            # road ends and tunnel portals
            if j > i:
                polys.append(road_footprint(r, s[i:j + 1]))
        S.append(np.stack([x, y, hd, z, np.tan(roll), left, right, end], 1)[m])
    if not S:
        return h
    S = np.vstack(S)
    foot = shapely.union_all(polys)
    shapely.prepare(foot)

    # candidate cells near any road sample, then exact triangle/footprint overlap
    reach = float(np.max(S[:, 5:7])) + 1.5 * c
    tree = cKDTree(S[:, :2])
    X, Y = np.meshgrid(np.arange(nx) * c, np.arange(ny) * c)
    near = np.isfinite(tree.query(np.stack([X.ravel(), Y.ravel()], 1), distance_upper_bound=reach)[0])
    near = near.reshape(ny, nx)
    cell_near = near[:-1, :-1] | near[:-1, 1:] | near[1:, 1:] | near[1:, :-1]
    iy, ix = np.nonzero(cell_near)
    corners = [(iy, ix), (iy, ix + 1), (iy + 1, ix + 1), (iy + 1, ix)]
    xy = lambda q: np.stack([q[1] * c, q[0] * c], -1)
    hit = np.zeros(ny * nx, bool)
    for t in ((0, 1, 2), (0, 2, 3)):                        # the two triangles of each cell
        ring = np.stack([xy(corners[i]) for i in t + (t[0],)], 1)
        touch = shapely.intersects(shapely.polygons(ring), foot)
        for i in t:
            hit[(corners[i][0] * nx + corners[i][1])[touch]] = True

    # clamp the touched vertices below the surface of the nearby road(s)
    vid = np.flatnonzero(hit)
    P = np.stack([(vid % nx) * c, (vid // nx) * c], 1)
    _, nb = tree.query(P, k=k)
    q = S[nb]                                                # (n, k, 8)
    dx, dy = P[:, None, 0] - q[..., 0], P[:, None, 1] - q[..., 1]
    ch, sh = np.cos(q[..., 2]), np.sin(q[..., 2])
    along, lat = dx * ch + dy * sh, -dx * sh + dy * ch
    lat_c = np.clip(lat, -q[..., 6], q[..., 5])
    zt = q[..., 3] + lat_c * q[..., 4] - clearance
    # every station a triangle at this vertex can span (crossfall may twist within one cell);
    # end stations also cover what lies beyond the road end
    abeam = (np.abs(along) <= c) | (q[..., 7] > 0)
    beside = np.abs(lat - lat_c) <= 1.5 * c                   # ignore other roads passing nearby (switchbacks)
    zt = np.where(abeam & beside, zt, np.inf)
    zt = zt.min(1)
    ok = np.isfinite(zt)
    flat = h.ravel()
    flat[vid[ok]] = np.minimum(flat[vid[ok]], zt[ok])
    return flat.reshape(ny, nx)
