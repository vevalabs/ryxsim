"""Countryside terrain: fBm + ridged noise with domain warping, valley carving driven by D8 flow
accumulation (priority-flood routing), thermal erosion, river mask and land cover.
`ruggedness` blends rolling farmland (0) into a mountain pass (1).
"""
from __future__ import annotations

import numpy as np
from scipy import ndimage

from ...config import CountrysideConfig, TerrainConfig
from ..base import Terrain
from ..hydro import flow_accumulation, land_cover, priority_flood, river_mask, thermal_erosion
from ..noise import Perlin, fbm, ridged

VERSION = 1              # bump whenever generate()'s output changes, so old hashes stop matching


def generate(t: TerrainConfig, g: CountrysideConfig, rng: np.random.Generator) -> Terrain:
    n = int(round(t.size / t.cell)) + 1
    xs = np.arange(n) * t.cell
    X, Y = np.meshgrid(xs, xs)
    r = float(np.clip(g.ruggedness, 0.0, 1.0))
    noise = Perlin(rng)

    f = 1.0 / 1400.0
    warp = 350.0 * (0.3 + r)
    wx = fbm(noise, X * f * 0.7 + 11.0, Y * f * 0.7 + 3.0, 4) * warp
    wy = fbm(noise, X * f * 0.7 - 7.0, Y * f * 0.7 + 19.0, 4) * warp
    Xw, Yw = X + wx, Y + wy

    base = fbm(noise, Xw * f, Yw * f, 5, gain=0.45)
    ridge = ridged(noise, Xw * f * 0.8 + 50, Yw * f * 0.8 - 30, 5, gain=0.5)
    base = (base - base.min()) / (np.ptp(base) + 1e-9)
    ridge = (ridge - ridge.min()) / (np.ptp(ridge) + 1e-9)
    shape = (1 - 0.7 * r) * base + 0.7 * r * ridge
    shape = shape ** (1.0 + 0.6 * r)          # flatter valley floors, sharper peaks
    relief = 35.0 + 300.0 * r
    tilt = rng.uniform(0, 2 * np.pi)
    h = 300.0 + relief * shape + 0.012 * (np.cos(tilt) * X + np.sin(tilt) * Y)

    # valley carving driven by drainage area
    for _ in range(2):
        _, recv, order = priority_flood(h, carve=True)
        acc = flow_accumulation(recv, order, h.size).reshape(h.shape)
        area = acc * t.cell ** 2 / 1e6
        depth = (4.0 + 22.0 * r) * np.sqrt(np.clip(area, 0, None))
        depth = np.minimum(depth, 10.0 + 40.0 * r)
        h = h - ndimage.gaussian_filter(depth, 2.5)
    h = thermal_erosion(h, t.cell, talus=0.9 - 0.3 * (1 - r))
    h = ndimage.gaussian_filter(h, 1.5)

    carved, recv, order = priority_flood(h, carve=True)
    # widen breach channels into valleys rather than 1-cell slots
    h = h - ndimage.gaussian_filter(h - carved, 2.0) * 1.0
    h = np.minimum(h, carved + 0.5)
    acc = flow_accumulation(recv, order, h.size).reshape(h.shape)
    area = acc * t.cell ** 2 / 1e6
    water = river_mask(area)
    h = np.where(water, np.minimum(h, carved) - 1.2, h)
    h = ndimage.gaussian_filter(h, 0.6)
    cover = land_cover(h, t.cell, water, noise)
    return Terrain(h=h, cell=t.cell, water=water, cover=cover, flow_area_km2=area)
