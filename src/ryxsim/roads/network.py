"""Stage 3 - network topology and routing orchestration.

Hierarchy:
  1. main roads   - minimum spanning tree over villages + tile entries (coarse costs),
                    plus at most one loop edge where the detour ratio is large;
  2. secondary    - each hamlet attaches to the cheapest point of the existing network;
  3. access       - each farm attaches the same way.
Every new route is intersected with the existing network: crossings become
junction nodes (X/T junctions), crossings close to an existing node snap to it.
Finally chains through degree-2 nodes are merged into single roads.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.sparse.csgraph import minimum_spanning_tree
from shapely.geometry import LineString, MultiPoint, Point

from ..config import RoadClass, Config
from .routing import CoarsePlanner, RoadProximity, route
from .settlements import Settlement
from ..terraform import Terrain


@dataclass
class Node:
    id: int
    x: float
    y: float
    kind: str
    z: float = 0.0


@dataclass
class Edge:
    id: int
    u: int
    v: int
    cls: RoadClass
    pts: np.ndarray
    method: str = ""


@dataclass
class Chain:
    """A road-to-be: polyline between two non-degree-2 nodes."""
    cls: RoadClass
    pts: np.ndarray
    start_node: int
    end_node: int
    methods: List[str] = field(default_factory=list)


@dataclass
class Network:
    """Stage 3 output: the routed graph merged into chains (the future roads)."""
    nodes: Dict[int, Node]
    chains: List[Chain]
    route_log: List[Tuple[str, str, float]]       # (class, routing method, length) per routed connection


def polyline_length(p):
    return float(np.sum(np.hypot(*np.diff(p, axis=0).T))) if len(p) > 1 else 0.0


def cumulative(p):
    return np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])


def project_on_polyline(p, q):
    """Return (segment index, point, arc length) of the closest point on p to q."""
    a, b = p[:-1], p[1:]
    ab = b - a
    t = np.clip(np.einsum("ij,ij->i", q - a, ab) / np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12), 0, 1)
    proj = a + ab * t[:, None]
    d = np.hypot(*(proj - q).T)
    i = int(np.argmin(d))
    cum = cumulative(p)
    return i, proj[i], cum[i] + t[i] * math.hypot(*ab[i])


class RoadNetwork:
    def __init__(self, cfg: Config, terrain: Terrain, rng: np.random.Generator, log=print):
        self.cfg, self.terrain, self.rng, self.log = cfg, terrain, rng, log
        self.nodes: Dict[int, Node] = {}
        self.edges: Dict[int, Edge] = {}
        self._nid = 0
        self._eid = 0
        self.classes = dict(cfg.roads)
        self.planners = {c.name: CoarsePlanner(terrain, c, cfg.network.coarse_cell) for c in self.classes.values()}
        self.route_log: List[Tuple[str, str, float]] = []
        self.proximity = RoadProximity(terrain.size)

    # ------------------------------------------------------------------ basics
    def add_node(self, x, y, kind) -> int:
        self._nid += 1
        self.nodes[self._nid] = Node(self._nid, float(x), float(y), kind)
        return self._nid

    def add_edge(self, u, v, cls, pts, method="") -> int:
        self._eid += 1
        pts = np.asarray(pts, float).copy()
        pts[0] = (self.nodes[u].x, self.nodes[u].y)
        pts[-1] = (self.nodes[v].x, self.nodes[v].y)
        self.edges[self._eid] = Edge(self._eid, u, v, cls, pts, method)
        return self._eid

    def degree(self, n) -> int:
        return sum((e.u == n) + (e.v == n) for e in self.edges.values())

    def split_edge(self, eid, q, kind="junction") -> int:
        e = self.edges.pop(eid)
        i, proj, _ = project_on_polyline(e.pts, np.asarray(q, float))
        n = self.add_node(proj[0], proj[1], kind)
        a = np.vstack([e.pts[: i + 1], proj])
        b = np.vstack([proj, e.pts[i + 1:]])
        self.add_edge(e.u, n, e.cls, a, e.method)
        self.add_edge(n, e.v, e.cls, b, e.method)
        return n

    def edge_at(self, q, tol=0.5):
        best, bd = None, tol
        for e in self.edges.values():
            _, proj, _ = project_on_polyline(e.pts, np.asarray(q, float))
            d = math.hypot(*(proj - q))
            if d < bd:
                best, bd = e.id, d
        return best

    def nearest_node(self, q, exclude=()):
        best, bd = None, float("inf")
        for n in self.nodes.values():
            if n.id in exclude or self.degree(n.id) == 0:
                continue
            d = math.hypot(n.x - q[0], n.y - q[1])
            if d < bd:
                best, bd = n.id, d
        return best, bd

    # ------------------------------------------------------------------ insertion with crossings
    def insert_route(self, u, v, cls, pts, method):
        """Insert a routed polyline, turning crossings with existing edges into nodes."""
        pts = np.asarray(pts, float)
        line = LineString(pts)
        cum = cumulative(pts)
        L = cum[-1]
        hits = []      # (arc length along new route, node id)
        snap_r = 0.5 * self.cfg.network.junction_min_spacing
        crossings = []
        for e in self.edges.values():
            inter = line.intersection(LineString(e.pts))
            if inter.is_empty:
                continue
            for g in getattr(inter, "geoms", [inter]):
                q = np.array(g.coords[0])
                along = line.project(Point(q))
                if 5.0 < along < L - 5.0:
                    crossings.append((along, q))
        crossings.sort(key=lambda c: c[0])
        for along, q in crossings:
            eid = self.edge_at(q)
            if eid is None:
                continue
            e = self.edges[eid]
            # snap to an endpoint of the crossed edge if close: keeps junctions apart
            # while guaranteeing the crossed road really passes through the node
            ends = [(math.hypot(self.nodes[k].x - q[0], self.nodes[k].y - q[1]), k) for k in (e.u, e.v)]
            dmin, kmin = min(ends)
            if dmin < snap_r:
                hits.append((float(line.project(Point(self.nodes[kmin].x, self.nodes[kmin].y))), kmin))
            else:
                hits.append((along, self.split_edge(eid, q)))
        hits.sort()
        seq = [(0.0, u)]
        for a, n in hits:
            if n != seq[-1][1] and n != v:
                seq.append((a, n))
        seq.append((L, v))
        for (a0, n0), (a1, n1) in zip(seq[:-1], seq[1:]):
            if n0 == n1 or a1 - a0 < 1.0:
                continue
            m = (cum > a0 + 1e-6) & (cum < a1 - 1e-6)
            sub = np.vstack([[self.nodes[n0].x, self.nodes[n0].y], pts[m], [self.nodes[n1].x, self.nodes[n1].y]])
            if any(((e.u, e.v) in ((n0, n1), (n1, n0))) for e in self.edges.values()):
                continue
            self.add_edge(n0, n1, cls, sub, method)

    def route_and_insert(self, u, v, cls):
        a = (self.nodes[u].x, self.nodes[u].y)
        b = (self.nodes[v].x, self.nodes[v].y)
        pts, method = route(self.terrain, self.planners[cls.name], a, b, cls, self.cfg.network.max_route_expansions,
                            roads=self.proximity)
        self.route_log.append((cls.name, method, polyline_length(pts)))
        self.insert_route(u, v, cls, pts, method)
        self.proximity.add(pts, cls.half_width)

    # ------------------------------------------------------------------ attachment
    def attach(self, n, cls, min_gap: float = 70.0):
        """Connect node n to the cheapest point on the current network."""
        planner = self.planners[cls.name]
        node = self.nodes[n]
        field_ = planner.cost_field(node.x, node.y)
        best = (float("inf"), None, None)
        closest = float("inf")
        for e in self.edges.values():
            cum = cumulative(e.pts)
            ss = np.arange(0.0, cum[-1], 10.0)
            qx, qy = np.interp(ss, cum, e.pts[:, 0]), np.interp(ss, cum, e.pts[:, 1])
            closest = min(closest, float(np.min(np.hypot(qx - node.x, qy - node.y))))
            ii = np.clip(np.rint(qy / planner.cell).astype(int), 0, planner.n - 1)
            jj = np.clip(np.rint(qx / planner.cell).astype(int), 0, planner.n - 1)
            c = field_[ii, jj]
            k = int(np.argmin(c))
            if c[k] < best[0]:
                best = (float(c[k]), e.id, np.array([qx[k], qy[k]]))
        if best[1] is None:
            return False
        if closest < min_gap:
            node.kind += "-roadside"       # already served by an adjacent road
            return False
        _, eid, q = best
        e = self.edges[eid]
        ends = [(math.hypot(self.nodes[k].x - q[0], self.nodes[k].y - q[1]), k) for k in (e.u, e.v)]
        dmin, kmin = min(ends)
        target = kmin if dmin < self.cfg.network.junction_min_spacing else self.split_edge(eid, q)
        self.route_and_insert(n, target, cls)
        return True

    # ------------------------------------------------------------------ build
    def build(self, settlements: List[Settlement]):
        ids = {}
        for s in settlements:
            ids.setdefault(s.kind, []).append(self.add_node(s.x, s.y, s.kind))
        core = ids.get("village", []) + ids.get("entry", [])
        if len(core) < 2:
            raise ValueError(f"the main road network needs at least 2 villages or tile entries, found {len(core)} "
                             f"(raise settlements.n_villages / n_entries, or use a larger tile)")
        planner = self.planners["main"]
        C = planner.cost_matrix([(self.nodes[i].x, self.nodes[i].y) for i in core])
        C = 0.5 * (C + C.T)
        # Prim-like growth with Steiner points: each core node joins the network at
        # its cheapest point, which produces natural T-junctions mid-road
        seed = int(np.argmin(C.sum(1)))
        connected = [seed]
        first = int(np.argsort(C[seed])[1])
        main = self.classes["main"]
        self.route_and_insert(core[seed], core[first], main)
        connected.append(first)
        while len(connected) < len(core):
            rest = [i for i in range(len(core)) if i not in connected]
            nxt = min(rest, key=lambda i: C[i, connected].min())
            if not self.attach(core[nxt], main, min_gap=0.0):
                break
            connected.append(nxt)
        self._add_loop(core, C)
        for cls, kind in ((self.classes["secondary"], "hamlet"), (self.classes["access"], "farm")):
            pending = list(ids.get(kind, []))
            pending.sort(key=lambda n: self.nearest_node((self.nodes[n].x, self.nodes[n].y), exclude=(n,))[1])
            for n in pending:
                if self.degree(n) == 0:
                    self.attach(n, cls)
        self._assign_node_elevations()

    def _network_distance(self):
        from scipy.sparse import lil_matrix
        from scipy.sparse.csgraph import shortest_path
        ids = sorted(self.nodes)
        pos = {k: i for i, k in enumerate(ids)}
        M = lil_matrix((len(ids), len(ids)))
        for e in self.edges.values():
            L = polyline_length(e.pts)
            a, b = pos[e.u], pos[e.v]
            M[a, b] = M[b, a] = L if M[a, b] == 0 else min(M[a, b], L)
        return shortest_path(M.tocsr(), directed=False), pos

    def _add_loop(self, core, C):
        """Add one redundant main road where the network detour is largest."""
        villages = [i for i, n in enumerate(core) if self.nodes[n].kind == "village"]
        if len(villages) < 3:
            return
        D, pos = self._network_distance()
        best, bp = 1.7, None
        for a in villages:
            for b in villages:
                if a < b:
                    straight = math.hypot(self.nodes[core[a]].x - self.nodes[core[b]].x,
                                          self.nodes[core[a]].y - self.nodes[core[b]].y)
                    ratio = D[pos[core[a]], pos[core[b]]] / max(straight, 1.0)
                    if np.isfinite(ratio) and ratio > best:
                        best, bp = ratio, (a, b)
        if bp is not None:
            self.route_and_insert(core[bp[0]], core[bp[1]], self.classes["main"])

    def _assign_node_elevations(self):
        t = self.terrain
        for n in self.nodes.values():
            ang = np.linspace(0, 2 * np.pi, 12, endpoint=False)
            xs = n.x + np.concatenate([[0], 15 * np.cos(ang), 30 * np.cos(ang)])
            ys = n.y + np.concatenate([[0], 15 * np.sin(ang), 30 * np.sin(ang)])
            n.z = float(np.mean(t.height(np.clip(xs, 0, t.size), np.clip(ys, 0, t.size), original=True)))

    # ------------------------------------------------------------------ chains
    def chains(self) -> List[Chain]:
        """Merge edges through degree-2 nodes into chains (future roads)."""
        deg = {n: self.degree(n) for n in self.nodes}
        inc: Dict[int, List[int]] = {}
        for e in self.edges.values():
            inc.setdefault(e.u, []).append(e.id)
            inc.setdefault(e.v, []).append(e.id)
        used, out = set(), []
        terminals = {n for n, d in deg.items() if d != 2 and d > 0}

        def walk(start, eid):
            pts, cls, n, methods = [], [], start, []
            while True:
                e = self.edges[eid]
                used.add(eid)
                p = e.pts if e.u == n else e.pts[::-1]
                pts.append(p if not pts else p[1:])
                cls.append(e.cls)
                methods.append(e.method)
                n = e.v if e.u == n else e.u
                if n in terminals:
                    break
                nxt = [x for x in inc[n] if x not in used]
                if not nxt:
                    break
                eid = nxt[0]
            best = max(cls, key=lambda c: c.priority)
            return Chain(best, np.vstack(pts), start, n, methods)

        for t in sorted(terminals):
            for eid in inc.get(t, []):
                if eid not in used:
                    out.append(walk(t, eid))
        # isolated cycles: promote one node to a terminal
        for eid in list(self.edges):
            if eid not in used:
                n = self.edges[eid].u
                terminals.add(n)
                out.append(walk(n, eid))
        return out
