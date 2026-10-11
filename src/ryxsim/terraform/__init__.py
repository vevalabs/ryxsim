"""Stage 1 - terrain: a Terrain grid from one of several generators, chosen by `terrain.generator`.

A generator is a module of generators/ named after it, with its arguments in [terrain.<name>]
(a section of config.TerrainConfig, whose fields are the generator names):
    VERSION: int                       bump when its output changes, so old terrain hashes stop matching
    generate(t, g, rng) -> Terrain     the raw terrain of a t.size tile on a t.cell grid
    params(g) -> dict (optional)       what of g enters the terrain hash; default: all of g's fields
where t is the [terrain] section (its seed filled in, see Config.resolved_terrain) and g the generator's own.
Shared building blocks live in noise.py (Perlin, fBm, ridged) and hydro.py (drainage, rivers, land cover);
metrics.py scores a terrain's realism.
"""
from __future__ import annotations

import hashlib
import importlib
import json
from dataclasses import asdict
from types import ModuleType

import numpy as np

from ..config import TERRAIN_GENERATORS, Config
from .base import ELEVATION, FIELD, FOREST, LANDCOVER, ROCK, Terrain, load_terrain, save_terrain
from .hydro import flow_accumulation, hydrology, priority_flood
from .noise import Perlin, fbm


def generator(name: str) -> ModuleType:
    """The generator module of `name`."""
    if name not in TERRAIN_GENERATORS:
        raise ValueError(f"unknown terrain generator {name!r}; one of {', '.join(TERRAIN_GENERATORS)}")
    return importlib.import_module(f"{__name__}.generators.{name}")


def terrain_params(s: Config) -> dict:
    """Everything the terrain depends on: generator, its version, seed, size, cell and the generator's params."""
    t, g = s.resolved_terrain(), s.generator_config()
    gen = generator(t.generator)
    own = gen.params(g) if hasattr(gen, "params") else asdict(g)
    return {"generator": t.generator, "version": gen.VERSION, "seed": int(t.seed),
            "size": float(t.size), "cell": float(t.cell), **own}


def terrain_hash(s: Config) -> str:
    """Deterministic 16-hex id of the terrain inputs: same parameters -> same hash -> same terrain."""
    return hashlib.sha256(json.dumps(terrain_params(s), sort_keys=True).encode()).hexdigest()[:16]


def generate_terrain(s: Config, rng: np.random.Generator) -> Terrain:
    """Raw terrain from the generator s.terrain.generator."""
    t = s.resolved_terrain()
    return generator(t.generator).generate(t, s.generator_config(), rng)
