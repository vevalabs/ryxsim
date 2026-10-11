"""Stages 3/4 support - terrain-aware routing.

* CoarsePlanner: 8-connected grid graph with the road-class cost function.
  Dijkstra on it gives (a) edge weights for topology decisions and (b) a
  cost-to-go field used as the hybrid A* heuristic (as in Dolgov et al.).
* hybrid_astar: continuous (x, y, heading) search with arc motion primitives,
  so minimum radius is respected and switchbacks emerge from the hard grade limit.
* RoadProximity: the roads routed so far; running along one of them (close and parallel, either way)
  costs extra, so new routes cross existing roads (which makes junctions) rather than shadow them.
"""
from __future__ import annotations

import heapq
import math
from typing import List, Optional, Tuple

import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from ..config import RoadClass
from ..terraform import FOREST, ROCK, Terrain

COVER_COST = {0: 0.0, FOREST: 0.12, ROCK: 0.9}
WATER_COST = 7.0
PARALLEL_COST = 4.0      # step multiplier added on top of an existing road, running parallel to it
PARALLEL_REACH = 10.0    # beyond both roads' half widths the penalty has faded out [m]
ENDPOINT_FREE = 60.0     # no penalty this close to the route's own ends (junction approaches) [m]


class RoadProximity:
    """Distance to the nearest routed road and that road's direction, on a raster of the tile."""

    def __init__(self, size: float, cell: float = 5.0):
        self.cell, self.n = cell, int(math.ceil(size / cell)) + 1
        self.on = np.zeros((self.n, self.n), bool)
        self.c2 = np.zeros((self.n, self.n))       # cos / sin of twice the road heading: axial, so a road
        self.s2 = np.zeros((self.n, self.n))       # and its reverse look the same
        self.half = np.zeros((self.n, self.n))     # half width of the road there
        self.dist = None

    def add(self, pts, half_width: float):
        pts = np.asarray(pts, float)
        seg = np.diff(pts, axis=0)
        L = np.hypot(seg[:, 0], seg[:, 1])
        for p, d, l in zip(pts[:-1], seg, L):
            if l < 1e-9:
                continue
            ts = np.arange(0.0, 1.0, 0.5 * self.cell / l)
            j = np.clip(np.rint((p[0] + ts * d[0]) / self.cell).astype(int), 0, self.n - 1)
            i = np.clip(np.rint((p[1] + ts * d[1]) / self.cell).astype(int), 0, self.n - 1)
            h2 = 2.0 * math.atan2(d[1], d[0])
            self.on[i, j] = True
            self.c2[i, j], self.s2[i, j], self.half[i, j] = math.cos(h2), math.sin(h2), half_width
        self.dist = None

    def _field(self):
        if self.dist is None:
            d, (ii, jj) = ndimage.distance_transform_edt(~self.on, return_indices=True)
            self.dist, self.ii, self.jj = d * self.cell, ii, jj
        return self.dist

    def penalty(self, x, y, h, half_width: float) -> float:
        """Extra step multiplier at (x, y) heading h: up to PARALLEL_COST on a road running the same way
        (or the opposite way), fading out with distance and with the angle between the two."""
        if not self.on.any():
            return 0.0
        dist = self._field()
        j = min(max(int(round(x / self.cell)), 0), self.n - 1)
        i = min(max(int(round(y / self.cell)), 0), self.n - 1)
        a, b = self.ii[i, j], self.jj[i, j]
        reach = half_width + self.half[a, b] + PARALLEL_REACH
        if dist[i, j] >= reach:
            return 0.0
        align = 0.5 * (1.0 + self.c2[a, b] * math.cos(2 * h) + self.s2[a, b] * math.sin(2 * h))   # cos^2 of the angle
        return PARALLEL_COST * align * (1.0 - dist[i, j] / reach)


def step_multiplier(cls: RoadClass, grade, cross, water, cover_cost, hard_penalty=0.0):
    g = np.abs(grade)
    m = 1.0 + 3.0 * (np.maximum(0.0, g - cls.g_soft) / (cls.g_max - cls.g_soft)) ** 2
    m = m + 0.6 * (cross / 0.35) ** 2 + cover_cost + WATER_COST * water
    if hard_penalty:
        m = m + np.where((g > cls.g_max) & (water < 0.5), hard_penalty, 0.0)
    return m


def bilinear(arr, cell, x, y):
    ny, nx = arr.shape
    fx = min(max(x / cell, 0.0), nx - 1 - 1e-9)
    fy = min(max(y / cell, 0.0), ny - 1 - 1e-9)
    j, i = int(fx), int(fy)
    tx, ty = fx - j, fy - i
    return ((arr[i, j] * (1 - tx) + arr[i, j + 1] * tx) * (1 - ty)
            + (arr[i + 1, j] * (1 - tx) + arr[i + 1, j + 1] * tx) * ty)


def bilinear_grid(arr, cell, x, y):
    ny, nx = arr.shape
    fx = np.clip(x / cell, 0, nx - 1 - 1e-9)
    fy = np.clip(y / cell, 0, ny - 1 - 1e-9)
    j, i = fx.astype(int), fy.astype(int)
    tx, ty = fx - j, fy - i
    return ((arr[i, j] * (1 - tx) + arr[i, j + 1] * tx) * (1 - ty)
            + (arr[i + 1, j] * (1 - tx) + arr[i + 1, j + 1] * tx) * ty)


class CoarsePlanner:
    def __init__(self, terrain: Terrain, cls: RoadClass, cell: float):
        self.terrain, self.cls, self.cell = terrain, cls, cell
        n = int(round(terrain.size / cell)) + 1
        self.n = n
        xs = np.arange(n) * cell
        X, Y = np.meshgrid(xs, xs)
        self.X, self.Y = X, Y
        # routing works on a smoothed surface: local bumps are absorbed by cut/fill,
        # the vertical alignment stage enforces the real grade limit afterwards
        self.hs = ndimage.gaussian_filter(terrain.original, 15.0 / terrain.cell)
        H = bilinear_grid(self.hs, terrain.cell, X, Y)
        gy, gx = np.gradient(H, cell)
        self.gx, self.gy = gx, gy
        W = terrain.is_water(X, Y).astype(float)
        C = np.vectorize(COVER_COST.get)(terrain.cover_at(X, Y)).astype(float)
        idx = np.arange(n * n).reshape(n, n)
        rows, cols, data = [], [], []
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == 0 and dj == 0:
                    continue
                si0, si1 = slice(max(0, -di), n - max(0, di)), slice(max(0, di), n - max(0, -di))
                sj0, sj1 = slice(max(0, -dj), n - max(0, dj)), slice(max(0, dj), n - max(0, -dj))
                d = cell * math.hypot(di, dj)
                grade = (H[si1, sj1] - H[si0, sj0]) / d
                hd = math.atan2(di, dj)
                gxm, gym = 0.5 * (gx[si0, sj0] + gx[si1, sj1]), 0.5 * (gy[si0, sj0] + gy[si1, sj1])
                cross = np.abs(-gxm * math.sin(hd) + gym * math.cos(hd))
                water = np.maximum(W[si0, sj0], W[si1, sj1])
                cov = 0.5 * (C[si0, sj0] + C[si1, sj1])
                m = step_multiplier(cls, grade, cross, water, cov, hard_penalty=25.0)
                rows.append(idx[si0, sj0].ravel())
                cols.append(idx[si1, sj1].ravel())
                data.append((d * m).ravel())
        self.graph = csr_matrix((np.concatenate(data), (np.concatenate(rows), np.concatenate(cols))),
                                shape=(n * n, n * n))

    def index(self, x, y) -> int:
        j = int(np.clip(round(x / self.cell), 0, self.n - 1))
        i = int(np.clip(round(y / self.cell), 0, self.n - 1))
        return i * self.n + j

    def cost_field(self, x, y) -> np.ndarray:
        return dijkstra(self.graph, indices=self.index(x, y)).reshape(self.n, self.n)

    def cost_matrix(self, pts) -> np.ndarray:
        ids = [self.index(x, y) for x, y in pts]
        d = dijkstra(self.graph, indices=ids)
        return d[:, ids]

    def path(self, a, b) -> np.ndarray:
        ia, ib = self.index(*a), self.index(*b)
        _, pred = dijkstra(self.graph, indices=ia, return_predecessors=True)
        out, k = [], ib
        while k >= 0 and k != ia:
            out.append(k)
            k = pred[k]
        out.append(ia)
        out = out[::-1]
        pts = np.array([[(k % self.n) * self.cell, (k // self.n) * self.cell] for k in out], float)
        pts[0], pts[-1] = a, b
        return pts


def _arc(x, y, h, k, L):
    if abs(k) < 1e-12:
        return x + L * math.cos(h), y + L * math.sin(h), h
    h2 = h + k * L
    return x + (math.sin(h2) - math.sin(h)) / k, y - (math.cos(h2) - math.cos(h)) / k, h2


def hybrid_astar(terrain: Terrain, planner: CoarsePlanner, start, goal, cls: RoadClass,
                 heur: np.ndarray, max_expansions: int = 60000, grade_scale: float = 1.0,
                 start_heading: Optional[float] = None, hw: float = 1.5,
                 roads: Optional[RoadProximity] = None) -> Optional[np.ndarray]:
    step = cls.route_step
    kmax = 1.0 / cls.route_radius
    curvs = (0.0, kmax / 3, -kmax / 3, 2 * kmax / 3, -2 * kmax / 3, kmax, -kmax)
    g_lim = cls.g_max * 1.15 * grade_scale
    size = terrain.size
    xy_res, h_bins = step / 3.0, 48
    hgrid, cell = planner.hs, terrain.cell
    gxf, gyf, pc = planner.gx, planner.gy, planner.cell
    water, cover = terrain.water, terrain.cover
    ny, nx = water.shape

    def wc(x, y):
        i = min(max(int(round(y / cell)), 0), ny - 1)
        j = min(max(int(round(x / cell)), 0), nx - 1)
        return float(water[i, j]), COVER_COST[int(cover[i, j])]

    gxg, gyg = goal
    X, Y, Hd, K, P, G = [], [], [], [], [], []
    heap, closed = [], {}

    def key(x, y, h):
        return (int(x // xy_res), int(y // xy_res), int(((h % (2 * math.pi)) / (2 * math.pi)) * h_bins) % h_bins)

    heads = [start_heading] if start_heading is not None else [i * 2 * math.pi / 16 for i in range(16)]
    for h0 in heads:
        X.append(start[0]); Y.append(start[1]); Hd.append(h0); K.append(0.0); P.append(-1); G.append(0.0)
        heapq.heappush(heap, (bilinear(heur, pc, *start), len(X) - 1))

    exp = 0
    while heap and exp < max_expansions:
        _, nid = heapq.heappop(heap)
        x, y, h = X[nid], Y[nid], Hd[nid]
        kk = key(x, y, h)
        if closed.get(kk, False):
            continue
        closed[kk] = True
        exp += 1
        if math.hypot(x - gxg, y - gyg) < 0.8 * step:
            path = []
            while nid >= 0:
                path.append((X[nid], Y[nid]))
                nid = P[nid]
            path = path[::-1]
            # replace the last state by the goal if the goal lies behind it (avoids hooks)
            if len(path) >= 2:
                hx, hy = math.cos(h), math.sin(h)
                if (gxg - x) * hx + (gyg - y) * hy < 0.25 * step:
                    path[-1] = (gxg, gyg)
                else:
                    path.append((gxg, gyg))
            else:
                path.append((gxg, gyg))
            return np.array(path)
        z0 = bilinear(hgrid, cell, x, y)
        for k in curvs:
            x2, y2, h2 = _arc(x, y, h, k, step)
            if not (1.0 <= x2 <= size - 1.0 and 1.0 <= y2 <= size - 1.0):
                continue
            if closed.get(key(x2, y2, h2), False):
                continue
            xm, ym, hm = _arc(x, y, h, k, 0.5 * step)
            z2 = bilinear(hgrid, cell, x2, y2)
            grade = (z2 - z0) / step
            w1, c1 = wc(xm, ym)
            w2, _ = wc(x2, y2)
            wat = max(w1, w2)
            if abs(grade) > g_lim and wat < 0.5:
                continue
            gxm, gym = bilinear(gxf, pc, xm, ym), bilinear(gyf, pc, xm, ym)
            cross = abs(-gxm * math.sin(hm) + gym * math.cos(hm))
            m = float(step_multiplier(cls, grade, cross, wat, c1))
            m += 0.15 * (abs(k) / kmax) ** 2
            if roads is not None and min(math.hypot(xm - start[0], ym - start[1]),
                                         math.hypot(xm - gxg, ym - gyg)) > ENDPOINT_FREE:
                m += roads.penalty(xm, ym, hm, cls.half_width)
            if k * K[nid] < 0:
                m += 0.25                      # discourage S-wiggles
            g2 = G[nid] + step * m
            X.append(x2); Y.append(y2); Hd.append(h2); K.append(k); P.append(nid); G.append(g2)
            heapq.heappush(heap, (g2 + hw * bilinear(heur, pc, x2, y2), len(X) - 1))
    return None


def route(terrain: Terrain, planner: CoarsePlanner, a, b, cls: RoadClass, max_expansions: int,
          heur: Optional[np.ndarray] = None, roads: Optional[RoadProximity] = None) -> Tuple[np.ndarray, str]:
    """Route from a to b, kept off the existing `roads`. Returns polyline and the method used."""
    if heur is None:
        heur = planner.cost_field(*b)
    for scale, hw, tag in ((1.0, 1.5, "hybrid"), (1.4, 1.5, "hybrid-relaxed"), (1.7, 3.0, "hybrid-greedy")):
        p = hybrid_astar(terrain, planner, a, b, cls, heur, max_expansions, scale, hw=hw, roads=roads)
        if p is not None:
            return p, tag
    return planner.path(a, b), "coarse"
