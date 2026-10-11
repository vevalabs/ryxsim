"""Stage 5 - horizontal alignment (planView).

Routed polyline -> smoothing -> Douglas-Peucker PIs -> merge of same-direction
PIs where that increases the radius -> symmetric spiral-arc-spiral per PI with
the largest radius whose tangent length fits -> geometry chain.

Each geometry starts exactly at the evaluated end of the previous one, so G1
continuity holds by construction (no accumulated drift).
"""
from __future__ import annotations

import functools
import math
from dataclasses import dataclass
from typing import List, Optional, Sequence

import numpy as np
from scipy import ndimage
from shapely.geometry import LineString, Point

from ..config import RoadClass
from .geometry import Arc, Line, ReferenceLine, Spiral, wrap_angle


def superelevation_rate(R: float, cls: RoadClass) -> float:
    if not np.isfinite(R) or R <= 0:
        return 0.0
    x = min(1.0, cls.r_min / R)
    return max(0.02, cls.e_max * (2 * x - x * x))


def spiral_length(R: float, delta: float, cls: RoadClass) -> float:
    runoff = superelevation_rate(R, cls) * cls.lane_width / 0.006
    Ls = max(R / 4.0, runoff)
    return float(min(Ls, 0.4 * abs(delta) * R, 160.0))


@functools.lru_cache(maxsize=4096)
def spiral_local_end(R: float, Ls: float):
    return Spiral(0, 0, 0, 0, Ls, 0.0, 1.0 / R).end if Ls > 1e-6 else (0.0, 0.0, 0.0)


@dataclass
class Curve:
    delta: float      # signed deflection
    R: float
    Ls: float
    T: float


def tangent_length(delta: float, R: float, cls: RoadClass) -> Curve:
    d = abs(delta)
    Ls = spiral_length(R, d, cls)
    th = Ls / (2 * R)
    xs, ys, _ = spiral_local_end(R, Ls)
    p = ys - R * (1 - math.cos(th))
    k = xs - R * math.sin(th)
    T = (R + p) * math.tan(d / 2) + k
    return Curve(delta, R, Ls, T)


def fit_radius(delta: float, t_max: float, cls: RoadClass, r_lo: float = 4.0) -> Curve:
    hi = cls.r_desired
    c = tangent_length(delta, hi, cls)
    if c.T <= t_max:
        return c
    lo = r_lo
    if tangent_length(delta, lo, cls).T > t_max:
        return tangent_length(delta, lo, cls)
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if tangent_length(delta, mid, cls).T <= t_max:
            lo = mid
        else:
            hi = mid
    return tangent_length(delta, lo, cls)


# ----------------------------------------------------------------------------- polyline prep
def resample(p: np.ndarray, step: float) -> np.ndarray:
    cum = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    n = max(2, int(math.ceil(cum[-1] / step)) + 1)
    s = np.linspace(0, cum[-1], n)
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], 1)


def smooth(p: np.ndarray, sigma_m: float, step: float) -> np.ndarray:
    if len(p) < 5 or sigma_m <= 0:
        return p
    q = ndimage.gaussian_filter1d(p, sigma_m / step, axis=0, mode="nearest")
    u = np.linspace(0, 1, len(p))[:, None]
    q += (p[0] - q[0]) * (1 - u) + (p[-1] - q[-1]) * u
    return q


def douglas_peucker(p: np.ndarray, eps: float) -> np.ndarray:
    keep = np.zeros(len(p), bool)
    keep[0] = keep[-1] = True
    stack = [(0, len(p) - 1)]
    while stack:
        a, b = stack.pop()
        if b <= a + 1:
            continue
        ab = p[b] - p[a]
        n = math.hypot(*ab) or 1e-12
        d = np.abs(ab[0] * (p[a + 1:b, 1] - p[a, 1]) - ab[1] * (p[a + 1:b, 0] - p[a, 0])) / n
        i = int(np.argmax(d))
        if d[i] > eps:
            m = a + 1 + i
            keep[m] = True
            stack += [(a, m), (m, b)]
    return p[keep]


def deflections(P: np.ndarray) -> np.ndarray:
    h = np.arctan2(np.diff(P[:, 1]), np.diff(P[:, 0]))
    return wrap_angle(np.diff(h))


def drop_collinear(P: np.ndarray, tol=math.radians(0.3), min_seg=0.5) -> np.ndarray:
    changed = True
    while changed and len(P) > 2:
        changed = False
        seg = np.hypot(*np.diff(P, axis=0).T)
        d = deflections(P)
        for i in range(1, len(P) - 1):
            if abs(d[i - 1]) < tol or seg[i - 1] < min_seg or (i == len(P) - 2 and seg[i] < min_seg):
                P = np.delete(P, i, axis=0)
                changed = True
                break
    return P


def _line_intersect(p1, d1, p2, d2):
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-12:
        return None
    t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den
    u = ((p2[0] - p1[0]) * d1[1] - (p2[1] - p1[1]) * d1[0]) / den
    return t, u


# ----------------------------------------------------------------------------- solver
def solve_curves(P: np.ndarray, cls: RoadClass, end_share=(0.85, 0.85)) -> List[Curve]:
    n = len(P)
    if n < 3:
        return []
    L = np.hypot(*np.diff(P, axis=0).T)
    d = deflections(P)
    demand = [tangent_length(d[i - 1], cls.r_desired, cls).T for i in range(1, n - 1)]
    tmax_left = np.zeros(n)   # budget on the segment before vertex i
    tmax_right = np.zeros(n)  # budget on the segment after vertex i
    for j in range(n - 1):
        dl = demand[j - 1] if 1 <= j <= n - 2 else 0.0         # vertex j uses its right segment
        dr = demand[j] if 1 <= j + 1 <= n - 2 else 0.0         # vertex j+1 uses its left segment
        cap = L[j] * (end_share[0] if j == 0 else end_share[1] if j == n - 2 else 0.999)
        tot = dl + dr
        f = 1.0 if tot <= cap else cap / tot
        tmax_right[j] = dl * f if dl else 0.0
        tmax_left[j + 1] = dr * f if dr else 0.0
    out = []
    for i in range(1, n - 1):
        out.append(fit_radius(d[i - 1], min(tmax_left[i], tmax_right[i]), cls))
    return out


def curve_mid_deviation(PI, h_in, c: Curve, path_line: LineString) -> float:
    d = abs(c.delta)
    th = c.Ls / (2 * c.R)
    xs, ys, _ = spiral_local_end(c.R, c.Ls)
    p = ys - c.R * (1 - math.cos(th))
    E = (c.R + p) / math.cos(d / 2) - c.R
    side = math.copysign(1.0, c.delta)
    bis = h_in + c.delta / 2 + side * math.pi / 2
    q = (PI[0] + E * math.cos(bis), PI[1] + E * math.sin(bis))
    return path_line.distance(Point(q))


def merge_pis(P: np.ndarray, cls: RoadClass, path_line: LineString, end_share) -> np.ndarray:
    """Greedily merge adjacent same-direction PIs where it raises the minimum radius."""
    improved = True
    it = 0
    while improved and it < 200 and len(P) > 3:
        improved = False
        it += 1
        curves = solve_curves(P, cls, end_share)
        d = deflections(P)
        order = np.argsort([c.R for c in curves])
        for k in order:
            i = k + 1                                   # vertex index of curve k
            if i + 1 > len(P) - 2:
                continue
            if d[i - 1] * d[i] <= 0:
                continue
            if abs(d[i - 1] + d[i]) > math.radians(150):
                continue
            d1 = P[i] - P[i - 1]
            d2 = P[i + 2] - P[i + 1]
            r = _line_intersect(P[i - 1], d1, P[i + 1], d2)
            if r is None or r[0] <= 0 or r[1] >= 0:
                continue
            Q = P[i - 1] + r[0] * d1
            P2 = np.vstack([P[:i], Q, P[i + 2:]])
            c2 = solve_curves(P2, cls, end_share)
            lo, hi = max(0, k - 1), min(len(curves), k + 3)
            old_min = min(c.R for c in curves[lo:hi])
            new_min = min(c.R for c in c2[max(0, k - 1):min(len(c2), k + 2)])
            if new_min <= old_min * 1.02:
                continue
            h_in = math.atan2(d1[1], d1[0])
            if curve_mid_deviation(Q, h_in, c2[k], path_line) > cls.max_fit_deviation:
                continue
            P = P2
            improved = True
            break
    return P


# ----------------------------------------------------------------------------- build
@dataclass
class AlignmentResult:
    ref: ReferenceLine
    pis: np.ndarray
    curves: List[Curve]


def build_chain(P: np.ndarray, curves: Sequence[Curve]) -> ReferenceLine:
    geoms = []
    x, y = float(P[0][0]), float(P[0][1])
    seg = np.diff(P, axis=0)
    h = math.atan2(seg[0][1], seg[0][0])
    s = 0.0

    def add(g):
        nonlocal x, y, h, s
        geoms.append(g)
        x, y, h = g.end
        s += g.length

    for i, c in enumerate(curves):
        PI = P[i + 1]
        u_in = np.array([math.cos(h), math.sin(h)])
        TS = PI - c.T * u_in
        ll = float(np.dot(TS - (x, y), u_in))
        if ll > 1e-6:
            add(Line(s, x, y, h, ll))
        sg = math.copysign(1.0, c.delta)
        k = sg / c.R
        arc_len = c.R * (abs(c.delta) - c.Ls / c.R)
        if c.Ls > 1e-6:
            add(Spiral(s, x, y, h, c.Ls, 0.0, k))
        if arc_len > 1e-6:
            add(Arc(s, x, y, h, arc_len, k))
        if c.Ls > 1e-6:
            add(Spiral(s, x, y, h, c.Ls, k, 0.0))
    u = np.array([math.cos(h), math.sin(h)])
    ll = float(np.dot(P[-1] - (x, y), u))
    if ll > 1e-3 or not geoms:
        add(Line(s, x, y, h, max(ll, 0.05)))
    return ReferenceLine(geoms)


def despike(P: np.ndarray, max_defl=math.radians(115)) -> np.ndarray:
    """Remove interior vertices that fold back on themselves (grid-path artefacts)."""
    changed = True
    while changed and len(P) > 2:
        changed = False
        d = deflections(P)
        i = int(np.argmax(np.abs(d)))
        if abs(d[i]) > max_defl:
            P = np.delete(P, i + 1, axis=0)
            changed = True
    return P


def fit_alignment(pts: np.ndarray, cls: RoadClass, protect_start: int = 0, protect_end: int = 0,
                  end_share=(0.85, 0.85), extra_smoothing: float = 0.0) -> AlignmentResult:
    """Fit an OpenDRIVE reference line to a routed polyline.

    protect_start/protect_end: number of leading/trailing points (junction approach
    stubs) excluded from smoothing and always kept as PIs.
    """
    pts = np.asarray(pts, float)
    head = pts[:protect_start]
    tail = pts[len(pts) - protect_end:] if protect_end else pts[:0]
    core = pts[protect_start:len(pts) - protect_end] if protect_end else pts[protect_start:]
    step = 4.0
    if len(core) >= 2 and np.hypot(*(core[-1] - core[0])) > 1.0:
        core = despike(resample(core, step))
        core = smooth(core, max(cls.smooth_sigma, extra_smoothing), step)
        core = douglas_peucker(core, cls.dp_tolerance)
    P = np.vstack([head, core, tail]) if len(head) or len(tail) else core
    P = drop_collinear(despike(P) if not (len(head) or len(tail)) else P)
    path_line = LineString(pts)
    P = merge_pis(P, cls, path_line, end_share)
    curves = solve_curves(P, cls, end_share)
    ref = build_chain(P, curves)
    return AlignmentResult(ref, P, curves)
