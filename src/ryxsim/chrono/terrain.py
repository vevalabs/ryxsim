"""The terrain grid as a Chrono mesh, and the Chrono folder of a bare terrain (no road modules needed)."""
from __future__ import annotations

import numpy as np
import shapely

from ..terraform import FOREST, ROCK
from .mesh import MeshBuilder, write_scene


def mesh_height(h, cell, x, y):
    """Height of the exported terrain mesh (split along the a-c diagonal, see add_terrain) at x, y."""
    ny, nx = h.shape
    u, v = np.asarray(x, float) / cell, np.asarray(y, float) / cell
    ix, iy = np.clip(np.floor(u).astype(int), 0, nx - 2), np.clip(np.floor(v).astype(int), 0, ny - 2)
    fx, fy = u - ix, v - iy
    ha, hb, hc, hd = h[iy, ix], h[iy, ix + 1], h[iy + 1, ix + 1], h[iy + 1, ix]
    return np.where(fx >= fy, ha + fx * (hb - ha) + fy * (hc - hb), ha + fy * (hd - ha) + fx * (hc - hd))


def grid_mesh(terrain, h=None, holes=None):
    """(vertices, triangles, keep) of the terrain grid with heights `h` (default terrain.h); `keep` is False
    on the triangles inside `holes` (a shapely geometry, e.g. tunnel footprints). Triangles are CCW seen
    from above, two per cell, split along the a-c diagonal (see mesh_height)."""
    h = terrain.h if h is None else h
    ny, nx = h.shape
    c = terrain.cell
    X, Y = np.meshgrid(np.arange(nx) * c, np.arange(ny) * c)
    verts = np.stack([X, Y, h], -1).reshape(-1, 3)
    idx = np.arange(ny * nx).reshape(ny, nx)
    a, b = idx[:-1, :-1].ravel(), idx[:-1, 1:].ravel()
    cc, d = idx[1:, 1:].ravel(), idx[1:, :-1].ravel()
    tri = np.concatenate([np.stack([a, b, cc], 1), np.stack([a, cc, d], 1)])
    keep = np.ones(len(tri), bool)
    if holes is not None:
        cen = verts[tri].mean(1)
        keep &= ~shapely.contains_xy(holes, cen[:, 0], cen[:, 1])
    return verts, tri, keep


def add_terrain(mb, terrain, mesh):
    """The triangles of `mesh` (grid_mesh) by land cover: water, forest, rock, grass."""
    verts, tri, keep = mesh
    cov = terrain.cover.ravel()[tri[:, 0]]
    water = terrain.water.ravel()[tri[:, 0]]
    groups = {"terrain_water": water, "terrain_forest": (cov == FOREST) & ~water,
              "terrain_rock": (cov == ROCK) & ~water}
    groups["terrain_grass"] = ~(groups["terrain_water"] | groups["terrain_forest"] | groups["terrain_rock"])
    for mat, m in groups.items():
        t = tri[m & keep]
        if not len(t):
            continue
        used, inv = np.unique(t, return_inverse=True)
        mb.add(mat, verts[used], inv.reshape(-1, 3))


def write_terrain(d, tag, terrain) -> str:
    """Chrono folder of a bare terrain (ground.obj is also the collision mesh; no paths); returns `d`."""
    mb = MeshBuilder()
    add_terrain(mb, terrain, grid_mesh(terrain, terrain.h.astype(np.float64)))
    return write_scene(d, tag, terrain, mb, [])
