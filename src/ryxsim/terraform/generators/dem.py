"""Real terrain: a [terrain] size m window of a projected DEM ([terrain.dem] path, around center),
resampled to the [terrain] cell grid, with rivers and land cover derived from its heights (hydro.hydrology; the
terrain seed drives the forest patches). The terrain keeps the DEM's georeference:
    ryxsim terraform --generator dem --dem-path tile_utm.tif
"""
from __future__ import annotations

import hashlib
import os
from dataclasses import replace

import numpy as np

from ...config import DemConfig, TerrainConfig
from ..base import Terrain
from ..dem import load_dem
from ..hydro import hydrology

VERSION = 1              # bump whenever generate()'s output changes, so old hashes stop matching
_SHA = {}                # (path, size, mtime) -> sha256: the hash is asked for more than once per run


def file_sha256(path) -> str:
    st = os.stat(path)
    key = (os.path.abspath(path), st.st_size, st.st_mtime_ns)
    if key not in _SHA:
        digest = hashlib.sha256()
        with open(path, "rb") as fh:
            for chunk in iter(lambda: fh.read(1 << 20), b""):
                digest.update(chunk)
        _SHA[key] = digest.hexdigest()
    return _SHA[key]


def _source(g: DemConfig) -> str:
    if g.path is None:
        raise ValueError("terrain.dem.path is not set: the DEM file to cut the terrain from")
    return os.path.join(g.path, "elevation.tif") if os.path.isdir(g.path) else g.path


def params(g: DemConfig) -> dict:
    """The DEM's content (not its path), the window centre and how the file is read."""
    return {"dem_sha256": file_sha256(_source(g)), "center": None if g.center is None else [float(c) for c in g.center],
            "input_cell": g.input_cell, "nodata": g.nodata}


def generate(t: TerrainConfig, g: DemConfig, rng: np.random.Generator) -> Terrain:
    patch = load_dem(_source(g), t.cell, size=t.size, center=g.center, nodata=g.nodata, dem_cell=g.input_cell)
    return replace(hydrology(patch.h, t.cell, rng), origin=patch.origin, crs=patch.crs)
