"""Stage 1 as its own pipeline, behind `ryxsim terraform` (any generator, dem included):
the terrain written to <outdir>/terrains/<hash>/ (elevation.tif, landcover.tif, realism.json and, as [export] says,
terrain.png and the Chrono terrain), where `generate` (pipeline.py) picks it up by hash.
"""
from __future__ import annotations

import json
import os
from dataclasses import asdict

import numpy as np

from ..errors import SceneError
from ..config import Config
from . import ELEVATION, generate_terrain, load_terrain, save_terrain, terrain_hash, terrain_params
from .metrics import realism_summary, terrain_realism


def terrain_path(outdir, ref):
    """elevation.tif of the terrain `ref` names: a hash under <outdir>/terrains/, a terrain folder or the file."""
    path = ref if os.path.exists(ref) else os.path.join(outdir, "terrains", ref)
    if os.path.isdir(path):
        path = os.path.join(path, ELEVATION)
    if not os.path.isfile(path):
        raise SceneError(f"no terrain {ref!r} (looked for {path}); create it with `ryxsim terraform`")
    return path


def terraform_stage(s: Config) -> dict:
    """Stage 1 on its own: the terrain of [terrain] (generator and its [terrain.<name>] arguments)
    written to `<outdir>/terrains/<terrain_hash>/` for `generate()`.

    Same (generator, version, seed, size, cell, generator params) -> same hash, same folder and the same terrain
    GeoTIFFs, so files that already exist are kept and not regenerated. The tags record the generator's own
    settings too ({name: {...}}), so a scene built on the terrain can report what it was made from.
    """
    th, params = terrain_hash(s), terrain_params(s)
    name, g = s.terrain.generator, s.generator_config()
    own = {k: os.path.basename(v) if isinstance(v, str) else v for k, v in asdict(g).items() if v is not None}
    title = ", ".join([f"{th}: {name}", f"seed {params['seed']}", *(f"{k} {v}" for k, v in own.items())])
    return _terrain_files(s, th, lambda: generate_terrain(s, np.random.default_rng(params["seed"])),
                          {"hash": th, **params, name: asdict(g)}, title)


def _terrain_files(s: Config, th, make, meta, title) -> dict:
    """<outdir>/terrains/<th>/: elevation.tif + landcover.tif from make() (kept if they exist), realism.json and,
    as [export] says, terrain.png and the Chrono terrain. files["terrain"] is the elevation.tif."""
    out = os.path.join(s.outdir, "terrains", th)
    os.makedirs(out, exist_ok=True)
    files = {"hash": th, "terrain": os.path.join(out, ELEVATION)}
    if os.path.exists(files["terrain"]):
        terrain = None      # loaded below only if a preview, Chrono export or metrics file is still missing
    else:
        terrain = make()
        save_terrain(out, terrain, **meta)

    def get_terrain():
        nonlocal terrain
        if terrain is None:
            terrain, _ = load_terrain(files["terrain"])
        return terrain

    if s.export.previews:
        files["plan"] = os.path.join(out, "terrain.png")
        if not os.path.exists(files["plan"]):
            t = get_terrain()
            from ..preview import render_terrain     # matplotlib: only when a preview is drawn

            render_terrain(files["plan"], t, f"{title}, {t.size:.0f} m, cell {t.cell:g} m")
    if s.export.chrono:
        files["chrono"] = os.path.join(out, "terrain_chrono")
        if not os.path.exists(os.path.join(files["chrono"], "scene.json")):
            from ..chrono.terrain import write_terrain  # shapely: only when exported

            write_terrain(files["chrono"], "terrain", get_terrain())
    files["realism"] = os.path.join(out, "realism.json")
    if not os.path.exists(files["realism"]):
        m = terrain_realism(get_terrain())
        with open(files["realism"], "w") as fh:
            json.dump({**m, "summary": realism_summary(m)}, fh, indent=1)
    return files
