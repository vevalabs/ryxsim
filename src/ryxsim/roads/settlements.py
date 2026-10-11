"""Stage 2 - settlement and node placement.

Candidates come from Poisson-disk sampling; each class (village, hamlet, farm)
is then chosen greedily by a randomised suitability score with class-specific
minimum spacing. Entry points sit on the tile boundary at gentle terrain.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List

import numpy as np
from scipy import ndimage

from ..config import Config
from ..terraform import Terrain


@dataclass
class Settlement:
    x: float
    y: float
    kind: str        # village / hamlet / farm / entry


def poisson_disk(size: float, radius: float, rng: np.random.Generator, margin: float, k: int = 20):
    """Bridson's algorithm in a square [margin, size - margin]^2."""
    lo, hi = margin, size - margin
    cell = radius / math.sqrt(2)
    n = int(math.ceil((hi - lo) / cell)) + 1
    grid = -np.ones((n, n), int)
    pts, active = [], []

    def put(p):
        pts.append(p)
        active.append(len(pts) - 1)
        grid[int((p[1] - lo) / cell), int((p[0] - lo) / cell)] = len(pts) - 1

    put(rng.uniform(lo, hi, 2))
    while active:
        a = active[rng.integers(len(active))]
        base = pts[a]
        found = False
        for _ in range(k):
            ang = rng.uniform(0, 2 * np.pi)
            rad = rng.uniform(radius, 2 * radius)
            p = base + rad * np.array([math.cos(ang), math.sin(ang)])
            if not (lo <= p[0] < hi and lo <= p[1] < hi):
                continue
            gi, gj = int((p[1] - lo) / cell), int((p[0] - lo) / cell)
            ok = True
            for ii in range(max(0, gi - 2), min(n, gi + 3)):
                for jj in range(max(0, gj - 2), min(n, gj + 3)):
                    q = grid[ii, jj]
                    if q >= 0 and np.hypot(*(pts[q] - p)) < radius:
                        ok = False
                        break
                if not ok:
                    break
            if ok:
                put(p)
                found = True
                break
        if not found:
            active.remove(a)
    return np.array(pts)


def suitability(terrain: Terrain, x, y):
    gx, gy = terrain.gradient(x, y)
    slope = np.hypot(gx, gy)
    flat = np.exp(-slope / 0.07)
    dist_water = terrain.nearest(ndimage.distance_transform_edt(~terrain.water) * terrain.cell, x, y)
    near_river = 0.55 + 0.45 * np.exp(-dist_water / 450.0)
    flood_safe = np.clip((dist_water - 25.0) / 40.0, 0.0, 1.0)
    h = terrain.height(x, y)
    hn = (h - terrain.original.min()) / (np.ptp(terrain.original) + 1e-9)
    return flat * near_river * flood_safe * (1.0 - 0.45 * hn)


def place_settlements(cfg: Config, terrain: Terrain, rng: np.random.Generator) -> List[Settlement]:
    margin = 180.0
    cand = poisson_disk(terrain.size, 120.0, rng, margin)
    score = suitability(terrain, cand[:, 0], cand[:, 1]) * rng.uniform(0.75, 1.0, len(cand))
    order = np.argsort(-score)
    chosen: List[Settlement] = []

    def far_enough(p, d):
        return all(math.hypot(p[0] - s.x, p[1] - s.y) >= d for s in chosen)

    for kind, count, spacing in (("village", cfg.settlements.n_villages, 0.30 * terrain.size),
                                 ("hamlet", cfg.settlements.n_hamlets, 0.14 * terrain.size),
                                 ("farm", cfg.settlements.n_farms, 0.08 * terrain.size)):
        got = 0
        for i in order:
            if got >= count:
                break
            p = cand[i]
            if score[i] <= 0.02 or not far_enough(p, spacing):
                continue
            chosen.append(Settlement(float(p[0]), float(p[1]), kind))
            got += 1

    # entry points on the boundary where the terrain is gentle and dry
    inset = 2.0
    t = np.arange(150.0, terrain.size - 150.0, 25.0)
    edge_pts = np.concatenate([
        np.stack([t, np.full_like(t, inset)], 1), np.stack([t, np.full_like(t, terrain.size - inset)], 1),
        np.stack([np.full_like(t, inset), t], 1), np.stack([np.full_like(t, terrain.size - inset), t], 1)])
    gx, gy = terrain.gradient(edge_pts[:, 0], edge_pts[:, 1])
    es = np.exp(-np.hypot(gx, gy) / 0.05) * (~terrain.is_water(edge_pts[:, 0], edge_pts[:, 1]))
    es = es * rng.uniform(0.6, 1.0, len(es))
    entries = []
    for i in np.argsort(-es):
        if len(entries) >= cfg.settlements.n_entries:
            break
        p = edge_pts[i]
        if all(math.hypot(p[0] - e[0], p[1] - e[1]) > 0.45 * terrain.size for e in entries):
            entries.append(p)
    chosen += [Settlement(float(p[0]), float(p[1]), "entry") for p in entries]
    return chosen
