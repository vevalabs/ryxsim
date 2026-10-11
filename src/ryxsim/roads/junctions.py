"""Stage 9 - junctions.

* approach_bearings / chain_points: approach-angle repair. Approach bearings at each junction
  are pushed apart to a minimum separation and every approach ends with a short radial
  straight, so the road meets the junction head-on at a flat plateau.
* build_junctions: one single-lane connecting road per permitted movement. Its
  reference line runs from the incoming lane's inner border to the outgoing lane's
  inner border (both lie on the approach reference lines), with a G1 Hermite
  paramPoly3, a C1 cubic elevation and a smoothly varying lane width.
"""
from __future__ import annotations

import math
from typing import Dict, List, Set, Tuple

import numpy as np

from .geometry import ReferenceLine, hermite_param_poly3, wrap_angle
from .model import Connection, Junction, LaneDef, LaneSectionDef, Poly3Profile, Road
from .network import cumulative


def junction_nodes(chains) -> Set[int]:
    cnt: Dict[int, int] = {}
    for c in chains:
        cnt[c.start_node] = cnt.get(c.start_node, 0) + 1
        cnt[c.end_node] = cnt.get(c.end_node, 0) + 1
    return {n for n, k in cnt.items() if k >= 2}


def spread_bearings(b: List[float], min_sep: float) -> List[float]:
    """Bearings at least min_sep apart (at most 95% of an even split), moved as little as possible (least
    squares) and kept in their order around the node, so that approach legs never cross each other."""
    n = len(b)
    if n < 2:
        return list(b)
    d = min(min_sep, 2 * math.pi / n * 0.95)
    order = np.argsort(b)
    a = np.array(b, float)[order]
    # cut the circle at the widest gap: the order then runs a[k], ..., a[k - 1] (+ 2 pi)
    k = int(np.argmax((np.roll(a, -1) - a) % (2 * math.pi))) + 1
    chain = np.concatenate([a[k:], a[:k] + 2 * math.pi])
    # x_{i+1} - x_i >= d  <=>  y = x - i d is non-decreasing: isotonic regression (pool adjacent violators)
    y = chain - d * np.arange(n)
    blocks = []                                  # [mean, count]
    for v in y:
        blocks.append([v, 1])
        while len(blocks) > 1 and blocks[-2][0] > blocks[-1][0]:
            (m2, c2), (m1, c1) = blocks.pop(), blocks.pop()
            blocks.append([(m1 * c1 + m2 * c2) / (c1 + c2), c1 + c2])
    x = np.concatenate([np.full(c, m) for m, c in blocks]) + d * np.arange(n)
    x = np.roll(x, k)
    x[:k] -= 2 * math.pi if k < n else 0.0
    out = np.empty(n)
    out[order] = (x + math.pi) % (2 * math.pi) - math.pi
    return list(out)


def approach_bearings(chains, nodes, jn: Set[int], cfg) -> Dict[Tuple[int, str], float]:
    """{(chain index, "start" / "end"): bearing of its radial approach leg} at every junction node."""
    rj = cfg.design.junction_radius
    apps: Dict[int, List[Tuple[int, str]]] = {}
    for ci, c in enumerate(chains):
        for contact, n in (("start", c.start_node), ("end", c.end_node)):
            if n in jn:
                apps.setdefault(n, []).append((ci, contact))
    dirs = {}
    for n, lst in apps.items():
        node = nodes[n]
        brg = []
        for ci, contact in lst:
            c = chains[ci]
            p = c.pts if contact == "start" else c.pts[::-1]
            _, q = leave_circle(p, (node.x, node.y), rj + c.cls.radial_approach + 15.0)
            brg.append(math.atan2(q[1] - node.y, q[0] - node.x))
        for (ci, contact), b in zip(lst, spread_bearings(brg, math.radians(cfg.design.min_approach_angle_deg))):
            dirs[(ci, contact)] = b
    return dirs


def leave_circle(p, centre, radius):
    """(distance along p, point) where the polyline p, from its first point on, leaves the circle around
    `centre` for the last time within its first half; a winding route can come back inside after
    leaving it, so the route is cut by straight distance, as the radial stubs are laid out."""
    cum = cumulative(p)
    d = np.hypot(p[:, 0] - centre[0], p[:, 1] - centre[1])
    inside = np.flatnonzero((d < radius) & (cum <= 0.5 * cum[-1]))
    i = int(inside[-1]) if len(inside) else 0
    if i + 1 >= len(p):
        return float(cum[i]), p[i]
    f = float(np.clip((radius - d[i]) / max(d[i + 1] - d[i], 1e-9), 0.0, 1.0)) if len(inside) else 0.0
    return float(cum[i] + f * (cum[i + 1] - cum[i])), p[i] + f * (p[i + 1] - p[i])


def chain_points(chains, nodes, dirs, cfg, only=None):
    """[(points, n head points, n tail points)] of every chain (or of the indices in `only`, None for the
    others): its route with radial approach legs along `dirs` (approach_bearings) at its junction ends."""
    rj = cfg.design.junction_radius
    out = []
    for ci, c in enumerate(chains):
        if only is not None and ci not in only:
            out.append(None)
            continue
        p = c.pts
        cum = cumulative(p)
        L = cum[-1]
        head, tail, lo, hi = [], [], -1.0, L + 1.0
        n_j = int((ci, "start") in dirs) + int((ci, "end") in dirs)
        # short roads between close junctions get shorter radial stubs
        avail = 0.45 * L / max(n_j, 1)
        ra = float(np.clip(avail - rj, 4.0, c.cls.radial_approach))
        keep_gap = float(np.clip(0.25 * avail, 5.0, 25.0))
        if (ci, "start") in dirs:
            n, b = nodes[c.start_node], dirs[(ci, "start")]
            u = np.array([math.cos(b), math.sin(b)])
            head = [np.array([n.x, n.y]) + rj * u, np.array([n.x, n.y]) + (rj + ra) * u]
            lo = leave_circle(p, (n.x, n.y), rj + ra + keep_gap)[0]
        if (ci, "end") in dirs:
            n, b = nodes[c.end_node], dirs[(ci, "end")]
            u = np.array([math.cos(b), math.sin(b)])
            tail = [np.array([n.x, n.y]) + (rj + ra) * u, np.array([n.x, n.y]) + rj * u]
            hi = L - leave_circle(p[::-1], (n.x, n.y), rj + ra + keep_gap)[0]
        mid = p[(cum > lo) & (cum < hi)]
        parts = ([np.array(head)] if head else []) + [mid.reshape(-1, 2)] + ([np.array(tail)] if tail else [])
        out.append((np.vstack(parts), len(head), len(tail)))
    return out


def _end_pose(road: Road, contact: str, incoming: bool):
    """Pose, [(lane id, width)] of the driving lanes in travel direction (inner first), elevation and slope
    (in travel direction) at a road end."""
    s = 0.0 if contact == "start" else road.length
    x, y, h = (float(v[0]) for v in road.ref.eval([s]))
    z = float(road.elev.eval(s))
    dz = float(road.elev.deriv(s))
    sec = road.sections[0] if contact == "start" else road.sections[-1]
    ds = s - sec.s
    if contact == "end":
        sign = -1 if incoming else 1
        hd = h if incoming else h + math.pi
        slope = dz if incoming else -dz
    else:
        sign = 1 if incoming else -1
        hd = h + math.pi if incoming else h
        slope = -dz if incoming else dz
    side = sec.right if sign < 0 else sec.left
    lanes = [(ln.id, float(ln.width(ds))) for ln in sorted(side, key=lambda ln: abs(ln.id)) if ln.type == "driving"]
    return (x, y), hd, lanes, z, slope


def build_junctions(roads: List[Road], nodes, jn: Set[int], first_id: int = 1000):
    by_node: Dict[int, List[Tuple[Road, str]]] = {}
    for r in roads:
        if r.start_node in jn:
            by_node.setdefault(r.start_node, []).append((r, "start"))
        if r.end_node in jn:
            by_node.setdefault(r.end_node, []).append((r, "end"))
    junctions, conn_roads, meta = [], [], {}
    rid, jid = first_id, 0
    for n, apps in sorted(by_node.items()):
        if len(apps) < 2:          # the other roads at the node were too short to build: a plain dead end
            continue
        jid += 1
        node = nodes[n]
        J = Junction(5000 + jid, f"junction_{jid}", n, node.x, node.y, node.z)
        cid = 0
        for A, ca in apps:
            if ca == "end":
                A.succ = {"elementType": "junction", "elementId": J.id}
            else:
                A.pred = {"elementType": "junction", "elementId": J.id}
        for A, ca in apps:
            for B, cb in apps:
                if A is B and ca == cb:
                    continue
                p0, h0, la, z0, g0 = _end_pose(A, ca, True)
                p1, h1, lb, z1, g1 = _end_pose(B, cb, False)
                if abs(float(wrap_angle(h1 - h0))) > math.radians(165):
                    continue                              # no U-turns
                geom = hermite_param_poly3(0.0, p0, h0, p1, h1)
                ref = ReferenceLine([geom])
                L = ref.length
                if L < 1e-6:
                    continue                              # coincident road ends: nothing to connect
                dzz = z1 - z0
                c = (3 * dzz / L - 2 * g0 - g1) / L
                d = (g0 + g1 - 2 * dzz / L) / L ** 2
                elev = Poly3Profile([(0.0, z0, g0, c, d)])
                # as many lanes as the wider end; a lane missing at one end opens from (or closes to) nothing
                lanes = []
                for k in range(max(len(la), len(lb))):
                    (ia, wa), (ib, wb) = (la[k] if k < len(la) else (None, 0.0)), (lb[k] if k < len(lb) else (None, 0.0))
                    dw = wb - wa
                    lanes.append(LaneDef(-(k + 1), "driving", "driving",
                                         [(0.0, wa, 0.0, 3 * dw / L ** 2, -2 * dw / L ** 3)],
                                         [{"sOffset": 0.0, "type": "none", "color": "standard"}], pred=ia, succ=ib))
                sec = LaneSectionDef(0.0, [], lanes, [{"sOffset": 0.0, "type": "none", "color": "standard"}])
                rid += 1
                cls = A.cls if A.cls.priority <= B.cls.priority else B.cls
                R = Road(rid, f"conn_{J.id}_{A.id}_{B.id}", cls, ref, elev, Poly3Profile([(0, 0, 0, 0, 0)]), [sec],
                         junction_id=J.id,
                         pred={"elementType": "road", "elementId": A.id, "contactPoint": ca},
                         succ={"elementType": "road", "elementId": B.id, "contactPoint": cb})
                conn_roads.append(R)
                cid += 1
                J.connections.append(Connection(cid, A.id, R.id, "start", [(ia, -(k + 1)) for k, (ia, _) in enumerate(la)]))
        junctions.append(J)
        meta[J.id] = apps
    return junctions, conn_roads, meta
