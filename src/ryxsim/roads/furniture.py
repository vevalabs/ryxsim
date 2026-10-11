"""Stage 7 - markings, objects and signals.

The functions return what they place; the pipeline collects it into a model.Furniture layer and
furnish() merges that into copies of the roads for the writer, exporters and checks.
"""
from __future__ import annotations

import math
from dataclasses import replace
from typing import Dict, List

import numpy as np
import shapely
from scipy.spatial import cKDTree
from shapely.geometry import Polygon

from .conform import surface_z
from .geometry import wrap_angle
from .model import Furniture, Road
from ..terraform import FOREST

EYE = 1.08


class Ids:
    def __init__(self, start=1):
        self.n = start - 1

    def __call__(self):
        self.n += 1
        return str(self.n)


def _runs(mask):
    out, i = [], 0
    while i < len(mask):
        if mask[i]:
            j = i
            while j + 1 < len(mask) and mask[j + 1]:
                j += 1
            out.append((i, j))
            i = j + 1
        else:
            i += 1
    return out


# ----------------------------------------------------------------------------- passing zones
def passing_sight(road: Road, terrain, cfg, step=10.0):
    cls, L = road.cls, road.length
    s = np.arange(0.0, L + 1e-6, step)
    u = np.linspace(0.0, 1.0, 34)[1:-1]
    structs = road.bridges + road.tunnels
    allowed = {}
    for d in (1, -1):
        # past a road end the sightline is checked up to the end (junction approaches are solid anyway)
        se_c = np.clip(s + d * cls.psd, 0, L)
        ss = s[:, None] + u[None, :] * (se_c - s)[:, None]
        x, y, _ = road.ref.eval(ss.ravel())
        x, y = x.reshape(ss.shape), y.reshape(ss.shape)
        xe, ye, _ = road.ref.eval(s)
        xt, yt, _ = road.ref.eval(se_c)
        ze, zt = road.elev.eval(s) + EYE, road.elev.eval(se_c) + EYE
        qx = xe[:, None] + u * (xt - xe)[:, None]
        qy = ye[:, None] + u * (yt - ye)[:, None]
        qz = ze[:, None] + u * (zt - ze)[:, None]
        ground = terrain.height(qx, qy) > qz
        lat = np.hypot(qx - x, qy - y)
        side = (terrain.cover_at(qx, qy) == FOREST) & (lat > cls.half_width + cfg.furniture.clear_zone)
        st = road.in_spans(ss, structs)
        blocked = ((ground & ~st) | side).any(axis=1)
        allowed[d] = ~blocked & ~road.in_spans(s, road.tunnels)
    return s, allowed


def passing_marks(road: Road, terrain, cfg):
    """No-passing centre lines from the sight distance: ({"no_passing_frac"}, (s, kind) or None,
    centre marks per lane section or None)."""
    cls = road.cls
    if cls.psd is None:
        return {"no_passing_frac": float("nan")}, None, None
    s, al = passing_sight(road, terrain, cfg)
    L = road.length
    jstart = road.pred is not None and road.pred.get("elementType") == "junction"
    jend = road.succ is not None and road.succ.get("elementType") == "junction"
    near = np.zeros_like(s, bool)
    if jstart:
        near |= s < 100
    if jend:
        near |= s > L - 100
    # extra lanes: overtaking stays in their own direction, so the centre line is solid
    climb = road.in_spans(s, road.climb["climbing_right"] + road.climb["climbing_left"] + road.climb.get("dual", []))
    for d in (1, -1):
        a = al[d] & ~near & ~climb
        for i, j in _runs(a):                          # short passing zones are not worth it
            if s[j] - s[i] < 150:
                a[i:j + 1] = False
        al[d] = a
    kind = np.where(al[1] & al[-1], "broken", np.where(al[1], "solid broken",
                    np.where(al[-1], "broken solid", "solid")))
    sections = []
    for k, sec in enumerate(road.sections):
        b = road.sections[k + 1].s if k + 1 < len(road.sections) else L + 1
        m = (s >= sec.s) & (s < b)
        marks, last = [], None
        for si, ki in zip(s[m], kind[m]):
            if ki != last:
                mk = {"sOffset": max(0.0, si - sec.s) if marks else 0.0, "type": str(ki), "color": "white",
                      "weight": "standard", "width": 0.12}
                if ki in ("broken", "solid"):
                    mk["laneChange"] = "both" if ki == "broken" else "none"
                marks.append(mk)
                last = ki
        sections.append(marks)
    return {"no_passing_frac": float(np.mean(kind == "solid"))}, (s, kind), sections


# ----------------------------------------------------------------------------- objects
class PavedIndex:
    """Paved footprints (all lanes but the border) of every road, for point-in-pavement queries."""

    def __init__(self, roads, step=1.0):
        self.ids, polys = [], []
        for r in roads:
            sr = r.ref.sample(step)
            left, right = r.extents(sr, paved_only=True)
            xl, yl = r.ref.offset_xy(sr, left)
            xr, yr = r.ref.offset_xy(sr, -right)
            self.ids.append(r.id)
            polys.append(Polygon(np.concatenate([np.stack([xl, yl], 1), np.stack([xr, yr], 1)[::-1]])).buffer(0))
        self.polys = np.array(polys, dtype=object)
        self.tree = shapely.STRtree(self.polys)

    def covered(self, x, y, exclude=None, margin=0.0):
        """Mask of points inside the pavement (grown by margin) of any road except `exclude`; and the ids hit."""
        x, y = np.asarray(x, float), np.asarray(y, float)
        m, hit = np.zeros(x.shape, bool), set()
        if not len(x):
            return m, hit
        box = shapely.box(x.min() - margin, y.min() - margin, x.max() + margin, y.max() + margin)
        for k in self.tree.query(box):
            if self.ids[k] == exclude:
                continue
            poly = self.polys[k].buffer(margin) if margin else self.polys[k]
            mk = shapely.contains_xy(poly, x, y)
            if mk.any():
                m |= mk
                hit.add(self.ids[k])
        return m, hit


def rail_t(o, s):
    """Lateral offset of a barrier at stations s (piecewise linear between its t knots)."""
    k = np.asarray(o.get("t_knots", [(o["s"], o["t"]), (o["s"] + o["length"], o["t"])]), float)
    return np.interp(s, k[:, 0], k[:, 1])


def width_breaks(road: Road, side: str):
    """Stations where any lane width on one side changes polynomial (lane sections and width records)."""
    out = []
    for sec in road.sections:
        out.append(sec.s)
        for ln in (sec.left if side == "left" else sec.right):
            out += [sec.s + w[0] for w in ln.widths]
    return np.unique(out)


RAIL_MIN_LENGTH = 30.0    # shorter guardrail pieces are dropped [m]
RAIL_KNOT_STEP = 5.0      # t knots along a guardrail (one <repeat> segment each) [m]
RAIL_CLEARANCE = 0.5      # keep guardrails this far from the pavement of other roads [m]


def guardrails(road: Road, terrain, cfg, ids: Ids, step=5.0, paved: PavedIndex = None):
    """Guardrails on high fills and bridge approaches, in the middle of the border lane: (objects, stats).

    The rail follows the border as the road widens (curve widening, climbing lanes) and is cut
    where it would cross another road's pavement (diverging roads at junctions).
    """
    L = road.length
    s = np.arange(2.0, L - 2.0, step)
    if len(s) < 2:
        return [], {}
    left, right = road.extents(s)
    total, objs = 0.0, []
    for sign, ext in ((-1, right), (1, left)):
        t_edge = sign * ext
        x, y = road.ref.offset_xy(s, sign * (ext + 2.0))
        fill = surface_z(road, s, t_edge) - terrain.height(x, y, original=True)
        need = fill > cfg.furniture.guardrail_fill_height
        for a, b in road.bridges:
            need |= (s > a - 40) & (s < b + 40)
        for i, j in _runs(need):
            a, b = max(1.0, s[i] - 10), min(L - 1.0, s[j] + 10)
            ss = np.append(np.arange(a, b, 1.0), b)
            full = road.extents(ss)[0 if sign > 0 else 1]
            pav = road.extents(ss, paved_only=True)[0 if sign > 0 else 1]
            tt = sign * 0.5 * (full + pav)                     # middle of the border lane
            keep = np.ones(len(ss), bool)
            if paved is not None:
                xr, yr = road.ref.offset_xy(ss, tt)
                keep = ~paved.covered(xr, yr, exclude=road.id, margin=RAIL_CLEARANCE)[0]
            breaks = width_breaks(road, "left" if sign > 0 else "right")
            for p, q in _runs(keep):
                if ss[q] - ss[p] < RAIL_MIN_LENGTH:
                    continue
                # knots on a regular step plus every width breakpoint: exact where widths are linear
                ks = np.arange(ss[p], ss[q], RAIL_KNOT_STEP)
                ks = np.unique(np.concatenate([ks, breaks[(breaks > ss[p]) & (breaks < ss[q])], [ss[q]]]))
                ks = ks[np.append(True, np.diff(ks) > 0.05)]           # no degenerate segments
                full = road.extents(ks)[0 if sign > 0 else 1]
                pav = road.extents(ks, paved_only=True)[0 if sign > 0 else 1]
                tk = sign * 0.5 * (full + pav)
                objs.append({"kind": "barrier", "id": ids(), "s": float(ks[0]), "t": float(tk[0]),
                             "length": float(ks[-1] - ks[0]), "height": 0.75, "name": "guardRail",
                             "t_knots": [(float(a_), float(b_)) for a_, b_ in zip(ks, tk)]})
                total += ss[q] - ss[p]
    return objs, {"guardrail_m": total}


def delineators(road: Road, ids: Ids, paved: PavedIndex = None, distance=50.0):
    """Edge posts every `distance` m, 0.25 m outside the road edge where it actually is (climbing lanes,
    widening, junction approaches); posts that would stand on another road's pavement are dropped."""
    L = road.length
    if L < 40:
        return []
    s = np.arange(10.0, L - 10.0 + 1e-6, distance)
    objs = []
    for sign, ext in zip((1, -1), road.extents(s)):
        t = sign * (ext + 0.25)
        x, y = road.ref.offset_xy(s, t)
        on = paved.covered(x, y, exclude=road.id, margin=0.25)[0] if paved is not None else np.zeros(len(s), bool)
        for si, ti in zip(s[~on], t[~on]):
            objs.append({"kind": "delineator", "id": ids(), "s": float(si), "t": float(ti),
                         "height": 1.0, "name": "delineator"})
    return objs


def trees(road: Road, terrain, cfg, rng, ids: Ids, budget: int, road_tree: cKDTree):
    if budget <= 0:
        return []
    L = road.length
    s = np.arange(15.0, L - 15.0, 12.0)
    if len(s) == 0:
        return []
    s = np.concatenate([s, s])
    sign = np.concatenate([-np.ones(len(s) // 2), np.ones(len(s) // 2)])
    left, right = road.extents(s)
    ext = np.where(sign > 0, left, right)
    t = sign * (ext + cfg.furniture.clear_zone + rng.uniform(0, 25, len(s)))
    x, y = road.ref.offset_xy(s, t)
    ok = (terrain.cover_at(x, y) == FOREST) & ~terrain.is_water(x, y)
    ok &= ~road.in_spans(s, road.bridges + road.tunnels)
    d, _ = road_tree.query(np.stack([x, y], 1))
    ok &= d > 4.5 + cfg.furniture.clear_zone
    idx = np.flatnonzero(ok)
    if len(idx) > budget:
        idx = rng.choice(idx, budget, replace=False)
    zoff = terrain.height(x, y) - road.elev.eval(s)
    return [{"kind": "tree", "id": ids(), "s": float(s[i]), "t": float(t[i]), "zOffset": float(zoff[i]),
             "height": float(rng.uniform(12, 26)), "radius": float(rng.uniform(2.0, 4.0)), "name": "tree"}
            for i in idx]


# ----------------------------------------------------------------------------- signals
def _sig(road, ids, s, orient, typ, sub="-1", value=None, unit=None, name=""):
    left, right = road.extents([s])
    t = -(right[0] + 1.5) if orient == "+" else left[0] + 1.5
    d = {"id": ids(), "s": float(np.clip(s, 0.0, road.length)), "t": float(t), "orientation": orient,
         "type": typ, "subtype": sub, "name": name}
    if value is not None:
        d["value"], d["unit"] = value, unit
    return d


def junction_signs(meta: Dict, ids: Ids):
    """Stop / yield signs on the minor approaches of every junction: [(road id, signal)]."""
    out = []
    for jid, apps in meta.items():
        brg = []
        for r, c in apps:
            s = r.length if c == "end" else 0.0
            h = float(r.ref.eval([s])[2][0])
            brg.append(h + math.pi if c == "end" else h)
        pr = [r.cls.priority for r, _ in apps]
        top = max(pr)
        cand = [i for i, p in enumerate(pr) if p == top]
        if len(cand) == 1:
            cand += [i for i, p in enumerate(pr) if p != top]
        best, pair = -1.0, (cand[0],)
        for a in cand:
            for b in cand:
                if a < b:
                    sc = abs(float(wrap_angle(brg[a] - brg[b])))
                    if pr[a] == top and pr[b] == top:
                        sc += 10.0
                    elif pr[a] == top or pr[b] == top:
                        sc += 5.0
                    if sc > best:
                        best, pair = sc, (a, b)
        for i, (r, c) in enumerate(apps):
            if i in pair:
                continue
            typ, nm = ("206", "stop") if r.cls.name == "access" else ("205", "yield")
            if c == "end":
                out.append((r.id, _sig(r, ids, r.length - 3.0, "+", typ, name=nm)))
            else:
                out.append((r.id, _sig(r, ids, 3.0, "-", typ, name=nm)))
    return out


def warning_signs(road: Road, ids: Ids):
    cls, L, g = road.cls, road.length, road.ref.geoms
    placed, out = {"+": [], "-": []}, []

    def free(o, sp):
        return 5 < sp < L - 5 and all(abs(sp - q) > 80 for q in placed[o])

    for i, geo in enumerate(g):
        if geo.kind != "arc" or 1.0 / max(abs(geo.k), 1e-9) >= cls.r_min:
            continue
        cs = g[i - 1].s if i > 0 and g[i - 1].kind == "spiral" else geo.s
        ce = (g[i + 1].s + g[i + 1].length) if i + 1 < len(g) and g[i + 1].kind == "spiral" else geo.s + geo.length
        left_turn = geo.k > 0
        sp = cs - cls.sign_lead
        if free("+", sp):
            out.append(_sig(road, ids, sp, "+", "103", "10" if left_turn else "20", name="curve"))
            placed["+"].append(sp)
        sm = ce + cls.sign_lead
        if free("-", sm):
            out.append(_sig(road, ids, sm, "-", "103", "20" if left_turn else "10", name="curve"))
            placed["-"].append(sm)
    s = np.arange(0.0, L, 5.0)
    gr = road.elev.deriv(s)
    for i, j in _runs(np.abs(gr) > 0.07):
        if s[j] - s[i] < 150:
            continue
        pct = int(round(100 * float(np.max(np.abs(gr[i:j + 1])))))
        down_plus = gr[i] < 0
        if s[i] - 20 > 5:
            out.append(_sig(road, ids, s[i] - 20, "+", "108" if down_plus else "110", "-1", pct, "%", "grade"))
        if s[j] + 20 < L - 5:
            out.append(_sig(road, ids, s[j] + 20, "-", "110" if down_plus else "108", "-1", pct, "%", "grade"))
    if cls.name != "access" and L > 60:
        out.append(_sig(road, ids, 8.0, "+", "274", "-1", int(cls.design_speed), "km/h", "speedLimit"))
        out.append(_sig(road, ids, L - 8.0, "-", "274", "-1", int(cls.design_speed), "km/h", "speedLimit"))
    return out


def furnish(roads: List[Road], furn: Furniture) -> List[Road]:
    """Copies of `roads` with the furniture layer applied (objects, signals, centre marks, stats)."""
    out = []
    for r in roads:
        marks = furn.center_marks.get(r.id)
        secs = r.sections if marks is None else [replace(sec, center_marks=m or sec.center_marks)
                                                 for sec, m in zip(r.sections, marks)]
        out.append(replace(r, sections=secs, objects=r.objects + furn.objects.get(r.id, []),
                           signals=r.signals + furn.signals.get(r.id, []), passing=furn.passing.get(r.id, r.passing),
                           stats={**r.stats, **furn.stats.get(r.id, {})}))
    return out
