"""Drainage and surface processes shared by the terrain generators (and DEM import): priority-flood
routing, flow accumulation, thermal erosion, river mask and land cover."""
from __future__ import annotations

import heapq

import numpy as np
from scipy import ndimage

from .base import FIELD, FOREST, ROCK, Terrain
from .noise import Perlin, fbm


_N8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def priority_flood(h: np.ndarray, eps: float = 1e-3, carve: bool = False):
    """Priority-flood depression filling (Barnes et al.) that also returns D8 receivers.

    The cell that floods a neighbour is its downstream receiver, so the pop order
    is a topological order from the outlets upstream. With carve=True depressions
    are breached (the outlet path is lowered) instead of filled, which avoids the
    straight-line drainage artefacts that filled flats produce.
    """
    ny, nx = h.shape
    flat = h.ravel().tolist()
    filled = list(flat)
    closed = bytearray(ny * nx)
    recv = [-1] * (ny * nx)
    heap = []
    for i in range(ny):
        for j in (0, nx - 1):
            k = i * nx + j
            if not closed[k]:
                closed[k] = 1
                heap.append((filled[k], k))
    for j in range(nx):
        for i in (0, ny - 1):
            k = i * nx + j
            if not closed[k]:
                closed[k] = 1
                heap.append((filled[k], k))
    heapq.heapify(heap)
    order = []
    push, pop = heapq.heappush, heapq.heappop
    while heap:
        z, k = pop(heap)
        order.append(k)
        i, j = divmod(k, nx)
        for di, dj in _N8:
            ni, nj = i + di, j + dj
            if 0 <= ni < ny and 0 <= nj < nx:
                nk = ni * nx + nj
                if not closed[nk]:
                    closed[nk] = 1
                    nz = filled[nk]
                    if nz <= z:
                        if carve:
                            # breach: lower the downstream path below the neighbour
                            target, cur = nz - eps, k
                            while cur >= 0 and filled[cur] >= target:
                                filled[cur] = target
                                target -= eps
                                cur = recv[cur]
                        else:
                            nz = z + eps
                            filled[nk] = nz
                    recv[nk] = k
                    push(heap, (nz, nk))
    return np.array(filled).reshape(ny, nx), np.array(recv), order


def flow_accumulation(recv, order, n):
    acc = [1.0] * n
    for k in reversed(order):
        r = recv[k]
        if r >= 0:
            acc[r] += acc[k]
    return np.array(acc)


def thermal_erosion(h, cell, talus=0.75, iterations=25, rate=0.25):
    dz_max = talus * cell
    for _ in range(iterations):
        for axis in (0, 1):
            d = np.diff(h, axis=axis)
            excess = np.where(np.abs(d) > dz_max, (np.abs(d) - dz_max) * np.sign(d), 0.0) * rate * 0.5
            if axis == 0:
                h[:-1, :] += excess
                h[1:, :] -= excess
            else:
                h[:, :-1] += excess
                h[:, 1:] -= excess
    return h


def river_mask(area_km2: np.ndarray) -> np.ndarray:
    """Rivers: the cells draining the most area (at least 0.35 km2), widened along the largest ones."""
    river_thresh = max(0.35, np.quantile(area_km2, 0.996))
    water = area_km2 > river_thresh
    water |= ndimage.binary_dilation(area_km2 > 4 * river_thresh, iterations=1)
    return water


def land_cover(h: np.ndarray, cell: float, water: np.ndarray, noise) -> np.ndarray:
    """FIELD / FOREST / ROCK from noise patches, slope and elevation; rivers stay FIELD."""
    ny, nx = h.shape
    X, Y = np.meshgrid(np.arange(nx) * cell, np.arange(ny) * cell)
    gy, gx = np.gradient(h, cell)
    slope = np.hypot(gx, gy)
    patch = fbm(noise, X / 500.0 + 101, Y / 500.0 - 77, 4)
    elev_n = (h - h.min()) / (np.ptp(h) + 1e-9)
    forest_score = patch + 1.6 * slope + 0.35 * elev_n
    cover = np.full(h.shape, FIELD, np.int8)
    cover[forest_score > 0.32] = FOREST
    cover[(slope > 0.85) | ((elev_n > 0.93) & (slope > 0.5))] = ROCK
    cover[water] = FIELD
    return cover


def hydrology(h: np.ndarray, cell: float, rng: np.random.Generator) -> Terrain:
    """Terrain of given (e.g. real DEM) heights with rivers and land cover derived by the generator's rules
    (`rng` draws the forest-patch noise). The heights are kept as they are: real valleys need no carving."""
    _, recv, order = priority_flood(h, carve=True)
    area = flow_accumulation(recv, order, h.size).reshape(h.shape) * cell ** 2 / 1e6
    water = river_mask(area)
    cover = land_cover(h, cell, water, Perlin(rng))
    return Terrain(h=h, cell=cell, water=water, cover=cover, flow_area_km2=area)
