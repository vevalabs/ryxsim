"""Road crossings: places where two road footprints overlap in plan outside a junction they share.

Such a crossing is only valid as a grade separation, one road on a bridge over the other with
CROSSING_CLEARANCE between the surfaces. find_crossings() locates them for the design stage (which lifts one
road, see grade_separate) and for the validation (check_crossings).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Tuple

import numpy as np
import shapely
from scipy.spatial import cKDTree
from shapely.geometry import Point

from .conform import road_footprint, surface_z
from .model import Road

CROSSING_CLEARANCE = 5.5   # surface to surface where roads cross [m]: 4.5 m headroom + 1 m deck
JUNCTION_MARGIN = 10.0     # around a shared junction, beyond its road ends, overlap is the junction's [m]
STEP = 1.0                 # surface sampling [m]


@dataclass
class Crossing:
    a: Road
    b: Road
    area: float                    # plan overlap [m2]
    xy: Tuple[float, float]        # its centroid
    separation: float              # smallest vertical distance of the two surfaces over the overlap [m]
    lift_a: float                  # how much a must rise to clear b (<= 0: already clear), and vice versa
    lift_b: float


def _surface(r: Road, step=STEP):
    """(s, x, y, z) of points covering the road's full width every `step` m."""
    s = r.ref.sample(step)
    left, right = r.extents(s)
    rows = []
    for k in range(int(math.ceil(max(left.max(), right.max()) / step)) + 1):
        for sign, w in ((1.0, left), (-1.0, right)):
            t = sign * np.minimum(k * step, w)
            x, y = r.ref.offset_xy(s, t)
            rows.append((s, x, y, surface_z(r, s, t)))
    return tuple(np.concatenate(c) for c in zip(*rows))


def _road_end_nodes(r: Road) -> Dict[int, Tuple[float, float]]:
    out = {}
    for node, s in ((r.start_node, 0.0), (r.end_node, r.length)):
        if node is not None:
            x, y, _ = r.ref.eval([s])
            out[node] = (float(x[0]), float(y[0]))
    return out


def find_crossings(roads: List[Road], node_xy: Dict[int, Tuple[float, float]]) -> List[Crossing]:
    """Footprint overlaps of every pair of (non-connecting) roads, less the area of a junction both roads
    end at: a disc around the node (`node_xy`) reaching JUNCTION_MARGIN past the roads' ends there."""
    roads = [r for r in roads if not r.is_connecting]
    feet = [road_footprint(r, r.ref.sample(STEP)) for r in roads]
    ends = [_road_end_nodes(r) for r in roads]
    tree = shapely.STRtree(feet)
    surfaces = {}
    out = []
    for i, j in sorted((int(i), int(j)) for i, j in zip(*tree.query(feet, predicate="intersects")) if i < j):
        a, b = roads[i], roads[j]
        ov = feet[i].intersection(feet[j])
        for n in sorted(set(ends[i]) & set(ends[j])):
            c = node_xy[n]
            reach = max(math.dist(c, ends[i][n]), math.dist(c, ends[j][n])) + JUNCTION_MARGIN
            ov = ov.difference(Point(c).buffer(reach))
        if ov.area < 1.0:
            continue
        for k in (i, j):
            if k not in surfaces:
                surfaces[k] = _surface(roads[k])
        za, zb = _heights_inside(surfaces[i], surfaces[j], ov)
        if not len(za):
            continue
        out.append(Crossing(a, b, float(ov.area), (float(ov.centroid.x), float(ov.centroid.y)),
                            float(np.abs(za - zb).min()), float((zb + CROSSING_CLEARANCE - za).max()),
                            float((za + CROSSING_CLEARANCE - zb).max())))
    return out


def _heights_inside(sa, sb, region):
    """Heights of both surfaces at a's surface points inside `region` (b's from its nearest point)."""
    _, xa, ya, za = sa
    inside = shapely.contains_xy(region, xa, ya)
    if not inside.any():
        return np.zeros(0), np.zeros(0)
    _, xb, yb, zb = sb
    _, k = cKDTree(np.stack([xb, yb], 1)).query(np.stack([xa[inside], ya[inside]], 1))
    return za[inside], zb[k]


def bound_along(r: Road, other: Road, side: int, share: float = 1.0, region_pad=5.0, step=5.0):
    """Elevation bound for `r`'s reference line at its ref.sample(step) stations where its cross-section
    meets other's footprint (grown by region_pad): side +1 = a floor to pass over `other`, -1 = a ceiling to
    pass under it; -inf / inf at the other stations. With share < 1, r takes only that share of
    the clearance, measured from the middle between the two surfaces as they are now; `other` makes up the rest."""
    s = r.ref.sample(step)
    bound = np.full(len(s), -np.inf * side)
    _, xo, yo, zo = _surface(other)
    foot = road_footprint(other, other.ref.sample(STEP), margin=region_pad)
    tree = cKDTree(np.stack([xo, yo], 1))
    left, right = r.extents(s)
    pick = np.maximum if side > 0 else np.minimum
    for t_frac in np.linspace(-1.0, 1.0, 9):
        t = np.where(t_frac >= 0, t_frac * left, t_frac * right)
        x, y = r.ref.offset_xy(s, t)
        hit = shapely.contains_xy(foot, x, y)
        if not hit.any():
            continue
        _, k = tree.query(np.stack([x[hit], y[hit]], 1))
        z_here = surface_z(r, s[hit], t[hit])
        base = zo[k] if share >= 1.0 else 0.5 * (zo[k] + z_here)
        need = base + side * share * CROSSING_CLEARANCE
        # the bound is for the centre line: a banked deck is lower on one side
        bound[hit] = pick(bound[hit], need - (z_here - surface_z(r, s[hit], 0.0)))
    return bound


def grade_separate(roads: List[Road], node_xy, redesign, rounds: int = 4):
    """Separate every crossing vertically: lift the road that needs the smaller lift (on a tie the lower
    class) over the other, else the other one, else raise one and lower the other by half the clearance
    each. `redesign(road, floor, ceiling)` plans a road's profile within the bounds (at its ref.sample(5.0)
    stations, see bound_along) and returns a function that applies it, or None if it cannot keep them.
    Bounds accumulate, so a road keeps clearing what it was separated from before."""
    floors, ceilings = {}, {}

    def plan(r, side, bound):
        store = floors if side > 0 else ceilings
        old = store.get(r.id)
        b = bound if old is None else (np.maximum if side > 0 else np.minimum)(old, bound)
        f = redesign(r, b if side > 0 else floors.get(r.id), b if side < 0 else ceilings.get(r.id))
        return f, store, b

    for _ in range(rounds):
        todo = [c for c in find_crossings(roads, node_xy) if c.separation < CROSSING_CLEARANCE - 1e-3]
        if not todo:
            return
        moved = set()
        for c in todo:
            if c.a.id in moved or c.b.id in moved:
                continue                    # one of them moved: measure again next round
            a, b = sorted([(c.lift_a, c.a.cls.priority, c.a.id, c.a, c.b), (c.lift_b, c.b.cls.priority, c.b.id, c.b, c.a)],
                          key=lambda o: o[:3])
            options = [[(a[3], +1, bound_along(a[3], a[4], +1))], [(b[3], +1, bound_along(b[3], b[4], +1))],
                       [(a[3], +1, bound_along(a[3], a[4], +1, 0.5)), (a[4], -1, bound_along(a[4], a[3], -1, 0.5))]]
            for option in options:
                plans = [plan(r, side, bound) for r, side, bound in option]
                if all(f is not None for f, _, _ in plans):
                    for (r, _, _), (f, store, bound) in zip(option, plans):
                        f()
                        store[r.id] = bound
                        moved.add(r.id)
                    break


def untangle_legs(roads: Dict[int, Road], node_xy, dirs: dict, leg, rebuild, rounds: int = 3):
    """Two roads that leave a junction and cross soon after have their approach legs the wrong way round:
    swap their bearings in `dirs` there and rebuild both (`rebuild(ids)` -> {id: Road}, deterministic); a swap
    is kept only if that crossing goes away without new ones. `leg(road, node)` is the road's key in `dirs` at a node
    (None if it has none there). `roads` ({id: Road}) is updated in place."""
    def bad(rs):
        return {(c.a.id, c.b.id) for c in find_crossings(list(rs.values()), node_xy)
                if c.separation < CROSSING_CLEARANCE - 1e-3}

    for _ in range(rounds):
        now, improved = bad(roads), False
        for ia, ib in sorted(now):
            a, b = roads[ia], roads[ib]
            shared = set(_road_end_nodes(a)) & set(_road_end_nodes(b))
            keys = [(leg(a, n), leg(b, n)) for n in sorted(shared)]
            keys = [k for k in keys if None not in k]
            if len(keys) != 1:
                continue
            ka, kb = keys[0]
            dirs[ka], dirs[kb] = dirs[kb], dirs[ka]
            roads.update(rebuild([ia, ib]))
            after = bad(roads)
            if (ia, ib) not in after and after <= now:
                now, improved = after, True
            else:                           # rebuilt rather than restored: rebuild() also keeps its own records
                dirs[ka], dirs[kb] = dirs[kb], dirs[ka]
                roads.update(rebuild([ia, ib]))
        if not improved:
            return


def check_crossings(roads: List[Road], junctions) -> dict:
    """Roads may only overlap in plan inside a junction they share, or else be grade separated: the value is
    how far the surfaces are short of CROSSING_CLEARANCE [m]."""
    from .validate import Check

    node_xy = {J.node: (J.x, J.y) for J in junctions}
    for r in roads:                     # dead ends at a node without a junction
        for n, xy in _road_end_nodes(r).items():
            node_xy.setdefault(n, xy)
    C = Check()
    C.items["road crossings: clearance shortfall [m]"]          # present (checked 0) when nothing crosses
    for c in find_crossings(roads, node_xy):
        C.add("road crossings: clearance shortfall [m]", max(0.0, CROSSING_CLEARANCE - c.separation), 1e-3,
              f"roads {c.a.id} x {c.b.id} at ({c.xy[0]:.0f}, {c.xy[1]:.0f}), {c.separation:.2f} m apart")
    return C.summary()
