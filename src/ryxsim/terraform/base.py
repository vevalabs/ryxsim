"""The Terrain grid every generator produces, its land-cover classes and its GeoTIFF files.

A terrain folder holds elevation.tif (float64 bands "ground" [m] and "flow_area_km2", metadata as JSON tags)
and landcover.tif (uint8 bands "cover" and "water"). Values sit on the grid nodes (AREA_OR_POINT=Point);
GeoTIFF rows run north to south, so the arrays here (row index = y) are flipped on the way in and out.
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field

import numpy as np

FIELD, FOREST, ROCK = 0, 1, 2
ELEVATION, LANDCOVER = "elevation.tif", "landcover.tif"


@dataclass
class Terrain:
    h: np.ndarray            # current (conformed) heights, shape (ny, nx); row index = y
    cell: float
    water: np.ndarray        # bool river mask
    cover: np.ndarray        # FIELD / FOREST / ROCK
    original: np.ndarray = field(default=None)
    flow_area_km2: np.ndarray = field(default=None)
    origin: tuple = (0.0, 0.0)    # (x, y) of grid node [0, 0] in `crs`; the .xodr frame has it at (0, 0)
    crs: str | None = None        # WKT of a real DEM's coordinate system; None = local metres

    def __post_init__(self):
        if self.original is None:
            self.original = self.h.copy()

    @property
    def shape(self):
        return self.h.shape

    @property
    def size(self):
        return (self.h.shape[1] - 1) * self.cell

    def _bilinear(self, arr, x, y):
        ny, nx = arr.shape
        fx = np.clip(np.asarray(x, float) / self.cell, 0, nx - 1 - 1e-9)
        fy = np.clip(np.asarray(y, float) / self.cell, 0, ny - 1 - 1e-9)
        j, i = np.floor(fx).astype(int), np.floor(fy).astype(int)
        tx, ty = fx - j, fy - i
        return ((arr[i, j] * (1 - tx) + arr[i, j + 1] * tx) * (1 - ty)
                + (arr[i + 1, j] * (1 - tx) + arr[i + 1, j + 1] * tx) * ty)

    def height(self, x, y, original=False):
        return self._bilinear(self.original if original else self.h, x, y)

    def nearest(self, arr, x, y):
        ny, nx = arr.shape
        j = np.clip(np.rint(np.asarray(x) / self.cell).astype(int), 0, nx - 1)
        i = np.clip(np.rint(np.asarray(y) / self.cell).astype(int), 0, ny - 1)
        return arr[i, j]

    def is_water(self, x, y):
        return self.nearest(self.water, x, y)

    def cover_at(self, x, y):
        return self.nearest(self.cover, x, y)

    def gradient(self, x, y, original=True):
        e = self.cell
        f = (lambda a, b: self.height(a, b, original))
        gx = (f(x + e, y) - f(x - e, y)) / (2 * e)
        gy = (f(x, y + e) - f(x, y - e)) / (2 * e)
        return gx, gy


def save_terrain(folder, terrain: Terrain, **meta):
    """Store the raw (unconformed) terrain in `folder` as landcover.tif and elevation.tif; `meta` (seed,
    ruggedness, ...) goes into elevation.tif's tags. elevation.tif is written last, so its presence means
    the folder is complete."""
    from rasterio.transform import from_origin

    os.makedirs(folder, exist_ok=True)
    ny, nx = terrain.shape
    c, (x0, y0) = terrain.cell, terrain.origin
    profile = dict(driver="GTiff", width=nx, height=ny, crs=terrain.crs, compress="deflate",
                   transform=from_origin(x0 - c / 2, y0 + (ny - 0.5) * c, c, c))
    _write(os.path.join(folder, LANDCOVER), {"cover": terrain.cover, "water": terrain.water}, "uint8", profile, {})
    bands = {"ground": terrain.original}
    if terrain.flow_area_km2 is not None:
        bands["flow_area_km2"] = terrain.flow_area_km2
    _write(os.path.join(folder, ELEVATION), bands, "float64", dict(profile, predictor=3),
           {k: json.dumps(v) for k, v in meta.items()})


def _write(path, bands, dtype, profile, tags):
    import rasterio

    with rasterio.open(path, "w", count=len(bands), dtype=dtype, **profile) as dst:
        dst.write(np.stack([np.asarray(a)[::-1] for a in bands.values()]).astype(dtype))
        dst.update_tags(AREA_OR_POINT="Point", **tags)
        for i, name in enumerate(bands, 1):
            dst.set_band_description(i, name)


def _read(path):
    """(bands by name with row 0 = south, cell, origin, crs WKT, tags) of a terrain GeoTIFF."""
    import rasterio

    with rasterio.open(path) as src:
        t = src.transform
        if t.b or t.d or t.e >= 0 or not math.isclose(t.a, -t.e, rel_tol=1e-9):
            raise ValueError(f"{path}: needs a north-up grid with square pixels (transform {tuple(t)[:6]})")
        bands = {name or f"band{i}": np.ascontiguousarray(a[::-1])
                 for i, (name, a) in enumerate(zip(src.descriptions, src.read()), 1)}
        origin = (t.c + t.a / 2, t.f + t.e * (src.height - 0.5))
        crs = src.crs.to_wkt() if src.crs and src.crs.is_projected else None   # GDAL reads "none" as LOCAL_CS
        return bands, t.a, origin, crs, src.tags()


def load_terrain(path):
    """Inverse of save_terrain -> (Terrain, meta), from a terrain folder or its elevation.tif.
    Only the first elevation band is required (landcover.tif defaults to all FIELD, no water); a square grid
    is assumed."""
    folder, elev = (path, os.path.join(path, ELEVATION)) if os.path.isdir(path) else (os.path.dirname(path), path)
    bands, cell, origin, crs, tags = _read(elev)
    h = next(iter(bands.values())).astype(float)
    if h.shape[0] != h.shape[1]:
        raise ValueError(f"{elev}: terrain must be a square grid, got {h.shape}")
    water, cover = np.zeros(h.shape, bool), np.full(h.shape, FIELD, np.int8)
    if os.path.isfile(os.path.join(folder, LANDCOVER)):
        lc = _read(os.path.join(folder, LANDCOVER))[0]
        water, cover = lc["water"].astype(bool), lc["cover"].astype(np.int8)
        bad = np.setdiff1d(np.unique(cover), (FIELD, FOREST, ROCK))
        if bad.size:
            raise ValueError(f"{os.path.join(folder, LANDCOVER)}: cover values must be {FIELD} (field), "
                             f"{FOREST} (forest) or {ROCK} (rock), found {bad.tolist()}")
    meta = {k: _json(v) for k, v in tags.items() if k != "AREA_OR_POINT"}
    return Terrain(h=h, cell=float(cell), water=water, cover=cover, flow_area_km2=bands.get("flow_area_km2"),
                   origin=origin, crs=crs), meta


def _json(text):
    try:
        return json.loads(text)
    except ValueError:
        return text              # a tag some other tool wrote
