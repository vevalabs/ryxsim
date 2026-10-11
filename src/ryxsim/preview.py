"""Preview renders: plan map and a longitudinal profile."""
from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LightSource
from matplotlib.patches import Polygon

from .terraform import FOREST

ROAD_COL = {"main": "#3a3a3a", "secondary": "#6b5f55", "access": "#9a7d5a"}


def _outline(r, step=2.0):
    s = r.ref.sample(step)
    left, right = r.extents(s)
    xl, yl = r.ref.offset_xy(s, left)
    xr, yr = r.ref.offset_xy(s, -right)
    return np.concatenate([np.stack([xl, yl], 1), np.stack([xr, yr], 1)[::-1]])


def _draw(ax, terrain, roads, junctions, nodes, extent=None, detail=False):
    ls = LightSource(315, 40)
    rgb = ls.shade(terrain.h, plt.cm.gist_earth, vert_exag=2.5, dx=terrain.cell, dy=terrain.cell, blend_mode="soft")
    S = terrain.size
    ax.imshow(rgb, origin="lower", extent=(0, S, 0, S))
    ax.imshow(np.ma.masked_where(terrain.cover != FOREST, np.ones_like(terrain.h)), origin="lower",
              extent=(0, S, 0, S), cmap="Greens", alpha=0.25, vmin=0, vmax=1.3)
    ax.imshow(np.ma.masked_where(~terrain.water, np.ones_like(terrain.h)), origin="lower",
              extent=(0, S, 0, S), cmap="Blues", vmin=0, vmax=1.2)
    for r in sorted(roads, key=lambda r: r.cls.priority):
        ax.add_patch(Polygon(_outline(r), closed=True, fc=ROAD_COL[r.cls.name], ec="none", zorder=3,
                             alpha=0.9 if r.is_connecting else 1.0))
        if r.is_connecting:
            continue
        for a, b in r.bridges:
            s = np.linspace(a, b, 30)
            x, y, _ = r.ref.eval(s)
            ax.plot(x, y, color="#00e5ff", lw=6 if detail else 3.5, zorder=4, solid_capstyle="butt")
        for a, b in r.tunnels:
            s = np.linspace(a, b, 30)
            x, y, _ = r.ref.eval(s)
            ax.plot(x, y, color="#ff00ff", lw=3, ls="--", zorder=4)
        if r.passing is not None:
            s, kind = r.passing
            x, y, _ = r.ref.eval(s)
            col = np.where(kind == "broken", "#ffffff", np.where(kind == "solid", "#ff3030", "#ffb000"))
            ax.scatter(x, y, c=col, s=4 if detail else 1.2, zorder=5, lw=0)
        for o in r.objects:
            if o["kind"] == "barrier":
                s = np.linspace(o["s"], o["s"] + o["length"], 20)
                x, y = r.ref.offset_xy(s, np.full_like(s, o["t"]))
                ax.plot(x, y, color="black", lw=1.2 if detail else 0.6, zorder=5)
            elif o["kind"] == "tree" and detail:
                x, y = r.ref.offset_xy(np.array([o["s"]]), np.array([o["t"]]))
                ax.scatter(x, y, s=o["radius"] * 6, c="#1d4d1d", zorder=4, lw=0)
        if detail:
            for sg in r.signals:
                x, y = r.ref.offset_xy(np.array([sg["s"]]), np.array([sg["t"]]))
                ax.scatter(x, y, marker="^", s=30, c="#ffd400", edgecolors="k", lw=0.5, zorder=6)
    for n in nodes.values():
        if n.kind in ("village", "hamlet", "farm", "entry") or n.kind.endswith("roadside"):
            ax.annotate(n.kind.split("-")[0], (n.x, n.y), fontsize=8 if detail else 6, color="white",
                        ha="center", va="bottom", zorder=7,
                        bbox=dict(boxstyle="round,pad=0.15", fc="black", alpha=0.45, lw=0))
    for J in junctions:
        ax.scatter([J.x], [J.y], s=50 if detail else 12, facecolors="none", edgecolors="#ff7f0e", lw=1, zorder=6)
    if extent:
        ax.set_xlim(extent[0], extent[1])
        ax.set_ylim(extent[2], extent[3])
    else:
        ax.set_xlim(0, S)
        ax.set_ylim(0, S)
    ax.set_aspect("equal")


def render_plan(path, terrain, roads, junctions, nodes, title=""):
    fig = plt.figure(figsize=(18, 9.5))
    ax1 = fig.add_axes([0.03, 0.06, 0.46, 0.86])
    ax2 = fig.add_axes([0.52, 0.06, 0.46, 0.86])
    _draw(ax1, terrain, roads, junctions, nodes)
    # zoom on the busiest junction
    if junctions:
        J = max(junctions, key=lambda j: len(j.connections))
        w = 260
        ext = (J.x - w, J.x + w, J.y - w, J.y + w)
        _draw(ax2, terrain, roads, junctions, nodes, ext, detail=True)
        ax1.add_patch(plt.Rectangle((ext[0], ext[2]), 2 * w, 2 * w, fill=False, ec="yellow", lw=1.2, zorder=8))
        ax2.set_title("Detail: centre line white = passing allowed, amber = one direction, red = no passing; "
                      "black = guardrail; cyan = bridge; ▲ signs", fontsize=9)
    ax1.set_title(title, fontsize=11)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def render_terrain(path, terrain, title=""):
    fig, ax = plt.subplots(figsize=(9.5, 9.5))
    _draw(ax, terrain, [], [], {})
    ax.set_title(title, fontsize=11)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def render_profile(path, road, prof):
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(14, 6.5), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
    s = np.linspace(0, road.length, 800)
    a1.plot(prof.ground_s, prof.ground_z, color="#8c6d46", lw=1, label="original ground (corridor mean)")
    a1.plot(s, road.elev.eval(s), color="#1f4e9e", lw=2, label="design profile")
    a1.scatter(prof.pvi_s, prof.pvi_z, s=14, c="#1f4e9e", marker="D", zorder=5, label="PVIs")
    for a, b in road.bridges:
        a1.axvspan(a, b, color="#00bcd4", alpha=0.25)
    for a, b in road.tunnels:
        a1.axvspan(a, b, color="#ff00ff", alpha=0.2)
    for a, b in road.climb.get("climbing_right", []) + road.climb.get("climbing_left", []):
        a1.axvspan(a, b, color="#ffb000", alpha=0.18)
    for a, b in road.climb.get("dual", []):
        a1.axvspan(a, b, color="#4caf50", alpha=0.15)
    a1.legend(loc="best", fontsize=8)
    a1.set_ylabel("z [m]")
    a1.set_title(f"Road {road.id} ({road.cls.name}, {road.length:.0f} m) – shaded: amber = climbing lane, "
                 f"green = two lanes each way, cyan = bridge, magenta = tunnel", fontsize=10)
    a2.plot(s, 100 * road.elev.deriv(s), color="#1f4e9e")
    a2.axhline(100 * road.cls.g_max, color="r", lw=0.8, ls="--")
    a2.axhline(-100 * road.cls.g_max, color="r", lw=0.8, ls="--")
    a2.set_ylabel("grade [%]")
    a2.set_xlabel("s [m]")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
