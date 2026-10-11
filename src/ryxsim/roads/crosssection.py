"""Stage 8 - cross-section: superelevation, lanes, widening, climbing lanes."""
from __future__ import annotations

import math
from typing import List, Tuple

import numpy as np

from .alignment import superelevation_rate
from ..config import RoadClass
from .geometry import ReferenceLine
from .model import LaneDef, LaneSectionDef, Poly3Profile

WIDEN_COEF = 32.0          # dW = WIDEN_COEF / R  (~ (8 m wheelbase)^2 / 2R)
CLIMB_GRADE = 0.045
CLIMB_MIN_RUN = 350.0
CLIMB_TAPER = 60.0
CLIMB_EXTRA = 100.0
END_CLEAR = 90.0


def roll_angle(k: float, cls: RoadClass) -> float:
    """Superelevation roll angle [rad]; positive = road falls to the right (OpenDRIVE)."""
    if abs(k) < 1e-9:
        return 0.0
    return -math.copysign(math.atan(superelevation_rate(1.0 / abs(k), cls)), k)


def build_superelevation(ref: ReferenceLine, cls: RoadClass) -> Poly3Profile:
    recs = []
    for g in ref.geoms:
        r0, r1 = roll_angle(g.k_start, cls), roll_angle(g.k_end, cls)
        recs.append((g.s, r0, (r1 - r0) / g.length, 0.0, 0.0))
    merged = []
    for r in recs:
        if merged and abs(merged[-1][2]) < 1e-12 and abs(r[2]) < 1e-12 and abs(merged[-1][1] - r[1]) < 1e-12:
            continue
        merged.append(r)
    return Poly3Profile(merged)


def climbing_intervals(elev: Poly3Profile, L: float) -> Tuple[List[Tuple[float, float]], List[Tuple[float, float]]]:
    s = np.arange(0.0, L, 5.0)
    g = elev.deriv(s)
    out = {"right": [], "left": []}
    for side, mask in (("right", g > CLIMB_GRADE), ("left", g < -CLIMB_GRADE)):
        i = 0
        while i < len(s):
            if mask[i]:
                j = i
                while j + 1 < len(s) and mask[j + 1]:
                    j += 1
                a, b = s[i], s[j]
                if b - a >= CLIMB_MIN_RUN:
                    if side == "right":
                        cs, ce = a, b + CLIMB_EXTRA
                    else:                         # traffic drives towards -s: crest is at smaller s
                        cs, ce = a - CLIMB_EXTRA, b
                    cs, ce = max(cs, END_CLEAR), min(ce, L - END_CLEAR)
                    if ce - cs >= 2 * CLIMB_TAPER + 150:
                        out[side].append((cs, ce))
                i = j + 1
            else:
                i += 1
    return out["right"], out["left"]


def _climb_width(s, cs, ce, W, Lt=CLIMB_TAPER):
    """Value and derivatives (f, f', f'', f''') of the climbing lane width at s."""
    if s < cs + Lt:
        u = (s - cs) / Lt
        return (W * (3 * u * u - 2 * u ** 3), W * (6 * u - 6 * u * u) / Lt, W * (6 - 12 * u) / Lt ** 2, -12 * W / Lt ** 3)
    if s > ce - Lt:
        u = (ce - s) / Lt
        return (W * (3 * u * u - 2 * u ** 3), -W * (6 * u - 6 * u * u) / Lt, W * (6 - 12 * u) / Lt ** 2, 12 * W / Lt ** 3)
    return (W, 0.0, 0.0, 0.0)


def climb_width_records(a: float, b: float, cs: float, ce: float, W: float):
    cuts = sorted({a, b} | {c for c in (cs, cs + CLIMB_TAPER, ce - CLIMB_TAPER, ce) if a < c < b})
    recs = []
    for p0 in cuts[:-1]:
        f, f1, f2, f3 = _climb_width(p0 + 1e-9, cs, ce, W)
        recs.append((p0 - a, f, f1, f2 / 2.0, f3 / 6.0))
    return recs


def driving_width_records(ref: ReferenceLine, a: float, b: float, cls: RoadClass):
    w = cls.lane_width
    if not cls.widening:
        return [(0.0, w, 0.0, 0.0, 0.0)]
    recs = []
    for g in ref.geoms:
        g0, g1 = g.s, g.s + g.length
        if g1 <= a + 1e-9 or g0 >= b - 1e-9:
            continue
        k0, k1 = abs(g.k_start), abs(g.k_end)
        slope = WIDEN_COEF * (k1 - k0) / g.length
        p0 = max(g0, a)
        val = w + WIDEN_COEF * (k0 + (k1 - k0) * (p0 - g0) / g.length)
        if WIDEN_COEF * max(k0, k1) < 0.05:
            val, slope = w, 0.0
        rec = (p0 - a, val, slope, 0.0, 0.0)
        if recs and abs(recs[-1][2]) < 1e-12 and abs(slope) < 1e-12 and abs(recs[-1][1] - val) < 1e-9:
            continue
        recs.append(rec)
    return recs or [(0.0, w, 0.0, 0.0, 0.0)]


def mark(kind: str, width=0.15, color="white", s_off=0.0):
    d = {"sOffset": s_off, "type": kind, "color": color}
    if kind != "none":
        d.update({"weight": "standard", "width": width, "laneChange": "both" if kind == "broken" else "none"})
    return d


def build_lane_sections(ref: ReferenceLine, elev: Poly3Profile, cls: RoadClass) -> Tuple[List[LaneSectionDef], dict]:
    L = ref.length
    right_iv, left_iv = climbing_intervals(elev, L) if cls.climbing_lanes else ([], [])
    cuts = sorted({0.0} | {c for iv in right_iv + left_iv for c in iv})
    secs: List[LaneSectionDef] = []
    edge = "none" if cls.name == "access" else "solid"
    for k, a in enumerate(cuts):
        b = cuts[k + 1] if k + 1 < len(cuts) else L
        mid = 0.5 * (a + b)
        sides = {}
        for side, ivs, sign in (("right", right_iv, -1), ("left", left_iv, 1)):
            active = [iv for iv in ivs if iv[0] <= mid <= iv[1]]
            lanes = [LaneDef(sign * 1, "driving", "driving", driving_width_records(ref, a, b, cls),
                             [mark("broken", 0.12) if active else mark(edge)])]
            if active:
                cs, ce = active[0]
                lanes.append(LaneDef(sign * 2, "driving", "climbing",
                                     climb_width_records(a, b, cs, ce, cls.lane_width), [mark("solid")]))
            n = len(lanes)
            lanes.append(LaneDef(sign * (n + 1), "shoulder", "shoulder", [(0.0, cls.shoulder_width, 0, 0, 0)], [mark("none")]))
            lanes.append(LaneDef(sign * (n + 2), "border", "border", [(0.0, cls.border_width, 0, 0, 0)], [mark("none")]))
            sides[side] = lanes
        center = [mark(cls.center_mark, 0.12)] if cls.center_mark != "none" else [mark("none")]
        secs.append(LaneSectionDef(a, sides["left"], sides["right"], center))
    # lane links between sections, matched by side and role
    for s0, s1 in zip(secs[:-1], secs[1:]):
        for side in ("left", "right"):
            A, B = getattr(s0, side), getattr(s1, side)
            for la in A:
                for lb in B:
                    if la.role == lb.role:
                        la.succ, lb.pred = lb.id, la.id
    info = {"climbing_right": right_iv, "climbing_left": left_iv}
    return secs, info
