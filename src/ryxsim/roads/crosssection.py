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
MAX_RELATIVE_GRADE = 0.006  # lane edge against the centre line while the roll changes (as alignment.spiral_length)
ROLL_STEP = 0.5            # superelevation sampling [m]
MIN_LAYOUT_RUN = 300.0     # shortest 1-1, 1-2 or 2-1 stretch of a road with climbing lanes, tapers included [m]


def roll_angle(k: float, cls: RoadClass) -> float:
    """Superelevation roll angle [rad]; positive = road falls to the right (OpenDRIVE)."""
    if abs(k) < 1e-9:
        return 0.0
    return -math.copysign(math.atan(superelevation_rate(1.0 / abs(k), cls)), k)


def build_superelevation(ref: ReferenceLine, cls: RoadClass) -> Poly3Profile:
    """Roll along the road: the curvature's roll (ramped over the spirals), changing no faster than
    MAX_RELATIVE_GRADE lets the lane edge rise against the centre line. Where a spiral is too short for that,
    the ramp reaches into the neighbouring geometries and a short curve gets less than its full roll; the
    road ends keep their roll (junctions)."""
    s = np.unique(np.concatenate([np.arange(0.0, ref.length, ROLL_STEP), [g.s for g in ref.geoms], [ref.length]]))
    target = np.zeros_like(s)
    for g in ref.geoms:
        r0, r1 = roll_angle(g.k_start, cls), roll_angle(g.k_end, cls)
        m = s >= g.s
        target[m] = r0 + (r1 - r0) * (s[m] - g.s) / g.length
    m = MAX_RELATIVE_GRADE / cls.lane_width                  # roll rate [rad/m]
    # largest m-Lipschitz function below the target and smallest above it; their mean keeps the target
    # wherever it already changes slowly enough
    below = np.minimum(m * s + np.minimum.accumulate(target - m * s),
                       -m * s + np.minimum.accumulate((target + m * s)[::-1])[::-1])
    above = np.maximum(-m * s + np.maximum.accumulate(target + m * s),
                       m * s + np.maximum.accumulate((target - m * s)[::-1])[::-1])
    roll = 0.5 * (below + above)
    for i, d in ((0, s), (-1, s[-1] - s)):                  # within reach of the end rolls
        roll = np.clip(roll, target[i] - m * d, target[i] + m * d)
    slope = np.diff(roll) / np.diff(s)
    recs = []
    for i in range(len(slope)):
        if recs and abs(recs[-1][2] - slope[i]) < 1e-9:
            continue
        recs.append((s[i], roll[i], slope[i], 0.0, 0.0))
    return Poly3Profile(recs)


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


def dual_road(ref: ReferenceLine, slope, cls: RoadClass) -> bool:
    """Whether the road gets two lanes each way over its whole length: the terrain slope at the road
    (`slope(x, y)`) is below cls.dual_max_slope on average."""
    if cls.dual_max_slope is None:
        return False
    x, y, _ = ref.eval(ref.sample(5.0))
    return float(np.mean(slope(x, y))) < cls.dual_max_slope


def merge_runs(ivs):
    """Sorted intervals with the touching or overlapping ones joined."""
    out = []
    for a, b in sorted(ivs):
        if out and a <= out[-1][1] + 1e-9:
            out[-1] = (out[-1][0], max(out[-1][1], b))
        else:
            out.append((a, b))
    return out


def lane_layout(L: float, right, left, min_len: float = MIN_LAYOUT_RUN):
    """[(a, b, left extra lane?, right extra lane?)] along the road from the climbing-lane intervals of each
    side, with no stretch shorter than `min_len`: climbing lanes keep `min_len` off the road ends, then the shortest stretch inside takes the layout of the neighbour with fewer extra
    lanes, or of the longer one, until none is left (a scrap of climbing lane goes rather than switching sides;
    a short gap between extra lanes closes)."""
    lo, hi = min_len, L - min_len
    clip = lambda ivs: [(max(a, lo), min(b, hi)) for a, b in ivs if min(b, hi) > max(a, lo)]
    right, left = clip(right), clip(left)
    cuts = sorted({0.0, L} | {v for iv in right + left for v in iv})
    on = lambda ivs, m: any(a <= m <= b for a, b in ivs)
    segs = []
    for a, b in zip(cuts[:-1], cuts[1:]):
        if b - a > 1e-9:
            segs.append([a, b, on(left, 0.5 * (a + b)), on(right, 0.5 * (a + b))])

    def merge():
        out = []
        for sg in segs:
            if out and out[-1][2:] == sg[2:]:
                out[-1][1] = sg[1]
            else:
                out.append(sg)
        return out

    segs = merge()
    while True:
        short = [i for i in range(1, len(segs) - 1) if segs[i][1] - segs[i][0] < min_len]
        if not short:
            return [tuple(sg) for sg in segs]
        i = min(short, key=lambda i: (segs[i][1] - segs[i][0], i))
        prev, nxt = segs[i - 1], segs[i + 1]
        segs[i][2:] = min((prev, nxt), key=lambda sg: (sg[2] + sg[3], sg[0] - sg[1]))[2:]
        segs = merge()


def build_lane_sections(ref: ReferenceLine, elev: Poly3Profile, cls: RoadClass,
                        dual: bool = False) -> Tuple[List[LaneSectionDef], dict]:
    """Lane sections of one road type over the whole road: two lanes each way (`dual`, see dual_road), or one
    lane each way with climbing lanes on long grades, laid out by lane_layout so that no 1-1, 1-2 or 2-1
    stretch is very short."""
    L = ref.length
    if dual:
        ext = {side: [(0.0, L, "dual")] for side in ("left", "right")}
        right_iv, left_iv = [], []
    else:
        climb_right, climb_left = climbing_intervals(elev, L) if cls.climbing_lanes else ([], [])
        layout = lane_layout(L, climb_right, climb_left)
        ext = {side: [(a, b, "climbing") for a, b in merge_runs([(sg[0], sg[1]) for sg in layout if sg[i]])]
               for side, i in (("left", 2), ("right", 3))}
        right_iv, left_iv = [(a, b) for a, b, _ in ext["right"]], [(a, b) for a, b, _ in ext["left"]]
    cuts = sorted({0.0} | {c for a, b, _ in ext["right"] + ext["left"] for c in (a, b)} - {L})
    secs: List[LaneSectionDef] = []
    edge = "none" if cls.name == "access" else "solid"
    for k, a in enumerate(cuts):
        b = cuts[k + 1] if k + 1 < len(cuts) else L
        mid = 0.5 * (a + b)
        sides = {}
        for side, sign in (("right", -1), ("left", 1)):
            active = [(role, (cs, ce)) for cs, ce, role in ext[side] if cs <= mid <= ce]
            lanes = [LaneDef(sign * 1, "driving", "driving", driving_width_records(ref, a, b, cls),
                             [mark("broken", 0.12) if active else mark(edge)])]
            if active:
                role, (cs, ce) = active[0]
                widths = driving_width_records(ref, a, b, cls) if role == "dual" else \
                    climb_width_records(a, b, cs, ce, cls.lane_width)
                lanes.append(LaneDef(sign * 2, "driving", role, widths, [mark("solid")]))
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
    info = {"climbing_right": right_iv, "climbing_left": left_iv, "dual": [(0.0, L)] if dual else []}
    return secs, info
