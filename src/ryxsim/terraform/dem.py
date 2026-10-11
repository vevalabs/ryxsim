"""Real terrain patches: read a projected DEM, cut a square window and resample it to the scene grid.

Formats: .tif/.tiff (GeoTIFF, including a terrain folder's elevation.tif; the folder itself works too),
.asc (ESRI ASCII grid) and .npy (bare grid, give its cell size). The DEM must be in metres
(a projected CRS such as UTM); reproject geographic tiles first, e.g.
    gdalwarp -t_srs EPSG:32633 -tr 5 5 -r bilinear tile.tif tile_utm.tif
"""
from __future__ import annotations

import math
import os

import numpy as np
from scipy import ndimage

from .base import ELEVATION, FIELD, Terrain


def _read_asc(path):
    head, n = {}, 0
    with open(path) as fh:
        for n, line in enumerate(fh):
            parts = line.split()
            if not parts or not parts[0][0].isalpha():
                break
            if len(parts) != 2:
                raise ValueError(f"{path}: bad ESRI ASCII grid header line {line.strip()!r}")
            head[parts[0].lower()] = float(parts[1])
        else:
            n += 1                 # header only (or an empty file): no grid rows
    missing = [k for k in ("ncols", "nrows", "cellsize") if k not in head]
    if missing:
        raise ValueError(f"{path}: not an ESRI ASCII grid with a single cellsize (header lacks {', '.join(missing)})")
    data = np.loadtxt(path, skiprows=n, ndmin=2)
    rows, cols, cell = int(head["nrows"]), int(head["ncols"]), head["cellsize"]
    if data.shape != (rows, cols):
        raise ValueError(f"{path}: grid is {data.shape}, header says {rows} x {cols}")
    if "xllcenter" in head:
        x0, y0 = head["xllcenter"] - cell / 2, head["yllcenter"] - cell / 2
    else:
        x0, y0 = head.get("xllcorner", 0.0), head.get("yllcorner", 0.0)
    return data[::-1], cell, head.get("nodata_value"), (x0, y0)


def _read_tif(path):
    import rasterio

    with rasterio.open(path) as src:
        if src.crs is not None and src.crs.is_geographic:
            raise ValueError(f"{path}: CRS {src.crs} is geographic (degrees); reproject it to metres (e.g. UTM) "
                             f"with gdalwarp -t_srs EPSG:<utm zone> first")
        units = src.crs.linear_units if src.crs is not None and src.crs.is_projected else "metre"
        if units.lower() not in ("metre", "meter", "m"):
            raise ValueError(f"{path}: CRS {src.crs} is in {units}, not metres; reproject it first, e.g. "
                             f"gdalwarp -t_srs EPSG:<utm zone>")
        t = src.transform
        if t.b or t.d or t.e >= 0 or not math.isclose(t.a, -t.e, rel_tol=1e-6):
            raise ValueError(f"{path}: needs a north-up grid with square pixels (transform {tuple(t)[:6]})")
        h = src.read(1).astype(float)
        return h[::-1], t.a, src.nodata, (t.c, t.f + t.e * src.height), src.crs.to_wkt() if src.crs else None


def _read_grid(path, dem_cell):
    """(heights with row 0 = south, cell size, nodata, (x, y) of the lower-left corner of the grid, CRS WKT)."""
    if os.path.isdir(path):
        path = os.path.join(path, ELEVATION)
    ext = os.path.splitext(path)[1].lower()
    if ext in (".tif", ".tiff"):
        return _read_tif(path)
    if ext == ".asc":
        return (*_read_asc(path), None)
    if ext == ".npy":
        if dem_cell is None:
            raise ValueError(f"{path}: a .npy DEM needs its cell size (dem_cell)")
        return np.load(path).astype(float), dem_cell, None, (-dem_cell / 2, -dem_cell / 2), None
    raise ValueError(f"{path}: unsupported DEM format {ext!r} (use .tif, .asc, .npy or a terrain folder)")


def load_dem(path, cell: float, size: float | None = None, center=None, nodata: float | None = None,
             dem_cell: float | None = None) -> Terrain:
    """Square window of a real DEM, resampled (bilinear) to `cell` metres; heights only (generators/dem.py adds rivers and land cover).

    `center` (x, y) is in the DEM's own coordinates (the GeoTIFF / .asc georeference; metres from the first
    grid node for .npy) and defaults to the middle of the tile; `size` is the window side in metres and
    defaults to the largest square that fits. Nodata cells are filled from their nearest valid neighbour.
    The patch keeps the DEM's georeference (Terrain.origin, Terrain.crs).
    """
    h, src, nd, (x0, y0), crs = _read_grid(path, dem_cell)
    if dem_cell is not None:
        src = dem_cell
    nodata = nd if nodata is None else nodata
    if src < 0.1:
        raise ValueError(f"{path}: cell size {src:g} looks like degrees; reproject the DEM to metres first")
    rows, cols = h.shape
    # pixel (i, j) has its centre at (x0 + (j + 0.5) src, y0 + (i + 0.5) src)
    if center is None:
        center = (x0 + cols * src / 2, y0 + rows * src / 2)
    if size is None:
        size = (min(rows, cols) - 1) * src
    n = int(round(size / cell)) + 1
    span = (n - 1) * cell
    fj = (center[0] - span / 2 + np.arange(n) * cell - x0) / src - 0.5
    fi = (center[1] - span / 2 + np.arange(n) * cell - y0) / src - 0.5
    if fj[0] < -1e-6 or fi[0] < -1e-6 or fj[-1] > cols - 1 + 1e-6 or fi[-1] > rows - 1 + 1e-6:
        ext = (x0 + src / 2, y0 + src / 2, x0 + (cols - 0.5) * src, y0 + (rows - 0.5) * src)
        raise ValueError(f"{path}: a {span:g} m window around ({center[0]:g}, {center[1]:g}) leaves the tile, whose "
                         f"grid nodes span x {ext[0]:g}..{ext[2]:g}, y {ext[1]:g}..{ext[3]:g}")
    fj, fi = np.clip(fj, 0, cols - 1), np.clip(fi, 0, rows - 1)
    # crop first (a tile can be far larger than the window), fill nodata, then sample
    j0, j1 = int(math.floor(fj[0])), int(math.ceil(fj[-1])) + 1
    i0, i1 = int(math.floor(fi[0])), int(math.ceil(fi[-1])) + 1
    h = h[i0:i1, j0:j1]
    bad = ~np.isfinite(h)
    if nodata is not None:
        bad |= h == nodata
    if bad.all():
        raise ValueError(f"{path}: no valid heights in the window")
    if bad.any():
        idx = ndimage.distance_transform_edt(bad, return_distances=False, return_indices=True)
        h = h[tuple(idx)]
    I, J = np.meshgrid(fi - i0, fj - j0, indexing="ij")
    h = ndimage.map_coordinates(h, [I, J], order=1, mode="nearest")
    return Terrain(h=h, cell=float(cell), water=np.zeros(h.shape, bool), cover=np.full(h.shape, FIELD, np.int8),
                   origin=(center[0] - span / 2, center[1] - span / 2), crs=crs)
