"""Stage 6 - vertical alignment (elevationProfile).

1. Tangent grades between PVIs solved as a bounded linear least-squares problem:
   variables are the grades (bounds = grade limit, flatter near junctions), so the
   grade constraint is a simple box constraint. Residuals: deviation from the
   ground (minimises earthwork), grade-change smoothing, fixed end elevations.
   Water crossings, a `floor` (a road to pass over) and a `ceiling` (one to pass under) add targets
   iteratively; the latter two also get PVIs of their own, so the grade can change right at the crossing.
2. Parabolic vertical curves at each PVI with length K * |A|, clamped to the space
   available; a parabola is exactly an OpenDRIVE cubic with d = 0.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional

import numpy as np
from scipy.optimize import lsq_linear

from ..config import RoadClass
from .geometry import ReferenceLine
from .model import Poly3Profile
from ..terraform import Terrain


@dataclass
class ProfileResult:
    profile: Poly3Profile
    pvi_s: np.ndarray
    pvi_z: np.ndarray
    grades: np.ndarray
    k_violations: int
    max_grade: float
    ground_s: np.ndarray
    ground_z: np.ndarray
    water_mask: np.ndarray


JUNCTION_FLAT_LEN = 25.0
JUNCTION_GRADE = 0.025


def ground_along(ref: ReferenceLine, terrain: Terrain, cls: RoadClass, ds: float = 5.0):
    s = ref.sample(ds)
    hw = 0.5 * cls.half_width
    zs = []
    for t in (-hw, 0.0, hw):
        x, y = ref.offset_xy(s, t)
        zs.append(terrain.height(x, y, original=True))
    x0, y0 = ref.offset_xy(s, 0.0)
    water = terrain.is_water(x0, y0)
    for t in (-cls.half_width, cls.half_width):
        x, y = ref.offset_xy(s, t)
        water |= terrain.is_water(x, y)
    return s, np.mean(zs, axis=0), water


def pvi_stations(L: float, cls: RoadClass, junc_start: bool, junc_end: bool) -> np.ndarray:
    a = JUNCTION_FLAT_LEN if junc_start and L > 3 * JUNCTION_FLAT_LEN else 0.0
    b = L - JUNCTION_FLAT_LEN if junc_end and L > 3 * JUNCTION_FLAT_LEN else L
    n = max(1, int(round((b - a) / cls.pvi_spacing)))
    inner = np.linspace(a, b, n + 1)
    st = list(inner)
    if a > 0:
        st = [0.0] + st
    if b < L:
        st = st + [L]
    return np.array(st)


def _with_crossing_pvis(pvi, s, mask, cls: RoadClass, min_gap: float = 20.0):
    """`pvi` plus a PVI at both ends of every run of `mask` (stations s), keeping min_gap from the others
    (the first and last PVI, which may hold a junction plateau, stay)."""
    extra = []
    d = np.diff(np.concatenate([[0], mask.astype(np.int8), [0]]))
    for i, j in zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1) - 1):
        extra += [s[i], s[j]]
    out = list(pvi)
    for e in extra:
        if all(abs(e - p) >= min_gap for p in out):
            out.append(e)
    return np.array(sorted(out))


def design_profile(ref: ReferenceLine, terrain: Terrain, cls: RoadClass,
                   z_start: Optional[float], z_end: Optional[float],
                   junc_start: bool, junc_end: bool, clearance: float = 5.0, floor=None,
                   ceiling=None) -> ProfileResult:
    """`floor` / `ceiling`: minimum / maximum elevation at the ground stations (ref.sample(5.0)), -inf / inf
    where there is none."""
    L = ref.length
    s, g, water = ground_along(ref, terrain, cls)
    floor = np.full(len(s), -np.inf) if floor is None else np.asarray(floor, float)
    ceiling = np.full(len(s), np.inf) if ceiling is None else np.asarray(ceiling, float)
    hard, cap = np.isfinite(floor), np.isfinite(ceiling)
    pvi = pvi_stations(L, cls, junc_start, junc_end)
    if hard.any() or cap.any():
        pvi = _with_crossing_pvis(pvi, s, hard | cap, cls)
    seg = np.diff(pvi)
    m = len(seg)
    # overlap of [0, s_i] with each grade interval -> z(s_i) = z0 + A @ grades
    A = np.clip(s[:, None] - pvi[None, :-1], 0.0, seg[None, :])
    lo = np.full(m, -cls.g_max)
    hi = np.full(m, cls.g_max)
    if junc_start and pvi[1] <= JUNCTION_FLAT_LEN + 1e-6 and m > 1:
        lo[0], hi[0] = -JUNCTION_GRADE, JUNCTION_GRADE
    if junc_end and seg[-1] <= JUNCTION_FLAT_LEN + 1e-6 and m > 1:
        lo[-1], hi[-1] = -JUNCTION_GRADE, JUNCTION_GRADE
    z0_fixed = z_start is not None
    z0 = z_start if z0_fixed else float(g[0])
    targets = g.copy()
    wts = np.ones_like(s)
    for it in range(12 if hard.any() or cap.any() else 5):
        rows, rhs = [A * wts[:, None]], [(targets - z0) * wts]
        if m > 1:
            lam = 3.0 * np.sqrt(cls.pvi_spacing)
            D = np.zeros((m - 1, m))
            D[np.arange(m - 1), np.arange(m - 1)] = -lam
            D[np.arange(m - 1), np.arange(1, m)] = lam
            rows.append(D)
            rhs.append(np.zeros(m - 1))
        if z_end is not None:
            rows.append(1e3 * seg[None, :])
            rhs.append(np.array([1e3 * (z_end - z0)]))
        M, b = np.vstack(rows), np.concatenate(rhs)
        if not z0_fixed:
            # free start elevation as an extra unbounded variable
            col = np.concatenate([wts, np.zeros(M.shape[0] - len(s))])
            if z_end is not None:
                col[-1] = 1e3
            M = np.hstack([col[:, None], M])
            b = b + col * z0
            res = lsq_linear(M, b, bounds=(np.concatenate([[-np.inf], lo]), np.concatenate([[np.inf], hi])))
            z0_cur, grades = float(res.x[0]), res.x[1:]
        else:
            res = lsq_linear(M, b, bounds=(lo, hi))
            z0_cur, grades = z0, res.x
        zs = z0_cur + A @ grades
        need = water & (zs < g + clearance)
        short, excess = hard & (zs < floor), cap & (zs > ceiling)
        if not need.any() and not short.any() and not excess.any():
            break
        targets = np.where(water, np.maximum(targets, g + clearance + 0.5), targets)
        wts = np.where(water, 20.0, wts)
        if hard.any():
            # aim above the floor by what the last solution still lacked
            targets = np.where(hard, np.maximum(targets, floor + 0.5) + np.where(short, floor - zs, 0.0), targets)
            wts = np.where(hard, 50.0, wts)
        if cap.any():
            targets = np.where(cap, np.minimum(targets, ceiling - 0.5) - np.where(excess, zs - ceiling, 0.0), targets)
            wts = np.where(cap, 50.0, wts)
    z0 = z0_cur
    # exact end elevation: distribute the residual over the interior grades
    if z_end is not None:
        err = z_end - (z0 + float(np.dot(seg, grades)))
        free = np.ones(m, bool)
        if m > 2:
            free[0] = not junc_start
            free[-1] = not junc_end
        grades = grades.copy()
        grades[free] += err / seg[free].sum()
    pvi_z = z0 + np.concatenate([[0.0], np.cumsum(seg * grades)])

    # vertical curves
    Lv = np.zeros(len(pvi))
    kviol = 0
    for i in range(1, len(pvi) - 1):
        Apct = abs(grades[i] - grades[i - 1]) * 100.0
        K = cls.k_crest if grades[i] < grades[i - 1] else cls.k_sag
        Lv[i] = max(K * Apct, 2.0) if Apct > 1e-8 else 0.0     # every grade change gets a curve (C1)
    want = Lv.copy()
    for j in range(m):                          # interval j between PVI j and j+1
        tot = 0.5 * (Lv[j] + Lv[j + 1])
        plateau = (j == 0 and junc_start and lo[0] == -JUNCTION_GRADE) or \
                  (j == m - 1 and junc_end and lo[-1] == -JUNCTION_GRADE)
        cap = (0.4 if plateau else 0.95) * seg[j]       # keep most of a junction plateau flat
        if tot > cap:
            f = cap / tot
            Lv[j] *= f
            Lv[j + 1] *= f
    kviol = int(np.sum(Lv[1:-1] < want[1:-1] * 0.98))
    recs = []
    recs.append((0.0, pvi_z[0], grades[0], 0.0, 0.0))
    for i in range(1, len(pvi) - 1):
        g1, g2 = grades[i - 1], grades[i]
        if Lv[i] <= 0.0 or abs(g2 - g1) < 1e-10:
            recs.append((pvi[i], pvi_z[i], g2, 0.0, 0.0))
            continue
        sa = pvi[i] - Lv[i] / 2
        recs.append((sa, pvi_z[i] - g1 * Lv[i] / 2, g1, (g2 - g1) / (2 * Lv[i]), 0.0))
        recs.append((pvi[i] + Lv[i] / 2, pvi_z[i] + g2 * Lv[i] / 2, g2, 0.0, 0.0))
    # merge records that start at the same s (keep the later one)
    clean = []
    for r in recs:
        if clean and abs(clean[-1][0] - r[0]) < 1e-9:
            clean[-1] = r
        else:
            clean.append(r)
    prof = Poly3Profile(clean)
    return ProfileResult(prof, pvi, pvi_z, grades, kviol, float(np.max(np.abs(grades))), s, g, water)
