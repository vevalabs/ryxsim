"""Format-independent data model. The writer maps it to OpenDRIVE XML."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

from ..config import RoadClass
from .geometry import ReferenceLine


class Poly3Profile:
    """Piecewise cubic f(s) = a + b ds + c ds^2 + d ds^3 (elevation, superelevation)."""

    def __init__(self, records: List[Tuple[float, float, float, float, float]]):
        recs = sorted(records, key=lambda r: r[0])
        self.records = [tuple(float(v) for v in r) for r in recs] or [(0.0, 0.0, 0.0, 0.0, 0.0)]
        self._s = np.array([r[0] for r in self.records])
        self._c = np.array([r[1:] for r in self.records])

    def _idx(self, s):
        return np.clip(np.searchsorted(self._s, s, side="right") - 1, 0, len(self._s) - 1)

    def eval(self, s):
        s = np.asarray(s, float)
        i = self._idx(s)
        ds = s - self._s[i]
        a, b, c, d = self._c[i].T
        return a + b * ds + c * ds ** 2 + d * ds ** 3

    def deriv(self, s):
        s = np.asarray(s, float)
        i = self._idx(s)
        ds = s - self._s[i]
        _, b, c, d = self._c[i].T
        return b + 2 * c * ds + 3 * d * ds ** 2


@dataclass
class LaneDef:
    id: int
    type: str                                   # driving / shoulder / border
    role: str                                   # driving / climbing / dual / shoulder / border
    widths: List[Tuple[float, float, float, float, float]] = field(default_factory=list)  # sOffset,a,b,c,d
    marks: List[dict] = field(default_factory=list)
    pred: Optional[int] = None
    succ: Optional[int] = None

    def width(self, ds):
        ds = np.asarray(ds, float)
        so = np.array([w[0] for w in self.widths])
        i = np.clip(np.searchsorted(so, ds, side="right") - 1, 0, len(so) - 1)
        c = np.array([w[1:] for w in self.widths])[i]
        x = ds - so[i]
        return c[..., 0] + c[..., 1] * x + c[..., 2] * x ** 2 + c[..., 3] * x ** 3


@dataclass
class LaneSectionDef:
    s: float
    left: List[LaneDef]          # ids 1, 2, ... (inner to outer)
    right: List[LaneDef]         # ids -1, -2, ... (inner to outer)
    center_marks: List[dict] = field(default_factory=list)

    def side_width(self, side: str, ds, paved_only=False):
        lanes = self.left if side == "left" else self.right
        tot = np.zeros_like(np.asarray(ds, float))
        for ln in lanes:
            if not (paved_only and ln.type == "border"):
                tot = tot + ln.width(ds)
        return tot

    def lane(self, lid: int) -> Optional[LaneDef]:
        for ln in self.left + self.right:
            if ln.id == lid:
                return ln
        return None


@dataclass
class Road:
    id: int
    name: str
    cls: RoadClass
    ref: ReferenceLine
    elev: Optional[Poly3Profile] = None
    superelev: Optional[Poly3Profile] = None
    sections: List[LaneSectionDef] = field(default_factory=list)
    junction_id: int = -1
    pred: Optional[dict] = None      # {'elementType','elementId','contactPoint'}
    succ: Optional[dict] = None
    start_node: Optional[int] = None
    end_node: Optional[int] = None
    objects: List[dict] = field(default_factory=list)
    signals: List[dict] = field(default_factory=list)
    bridges: List[Tuple[float, float]] = field(default_factory=list)   # (s_start, s_end)
    tunnels: List[Tuple[float, float]] = field(default_factory=list)
    stats: Dict[str, float] = field(default_factory=dict)
    climb: Dict[str, List[Tuple[float, float]]] = field(default_factory=dict)   # climbing_right / climbing_left spans
    passing: Optional[Tuple[np.ndarray, np.ndarray]] = None   # (s, centre-line kind) samples, for the plan preview

    @property
    def length(self) -> float:
        return self.ref.length

    @property
    def is_connecting(self) -> bool:
        return self.junction_id != -1

    def extents(self, s, paved_only=False):
        """Total width (all lanes, or without the border with paved_only) left and right of the reference line."""
        s = np.atleast_1d(np.asarray(s, float))
        left = np.zeros_like(s)
        right = np.zeros_like(s)
        starts = np.array([sec.s for sec in self.sections])
        idx = np.clip(np.searchsorted(starts, s, side="right") - 1, 0, len(starts) - 1)
        for i in np.unique(idx):
            m = idx == i
            sec = self.sections[i]
            left[m] = sec.side_width("left", s[m] - sec.s, paved_only)
            right[m] = sec.side_width("right", s[m] - sec.s, paved_only)
        return left, right

    def in_spans(self, s, spans):
        s = np.asarray(s, float)
        m = np.zeros(s.shape, bool)
        for a, b in spans:
            m |= (s >= a) & (s <= b)
        return m


@dataclass
class Connection:
    id: int
    incoming: int
    connecting: int
    contact: str          # contact point on the connecting road ('start')
    lane_links: List[Tuple[int, int]]   # (incoming road lane, connecting road lane)


@dataclass
class Junction:
    id: int
    name: str
    node: int
    x: float
    y: float
    z: float
    connections: List[Connection] = field(default_factory=list)


@dataclass
class Furniture:
    """What the furniture stage adds to the roads, by road id; furniture.furnish() merges it into copies."""
    objects: Dict[int, List[dict]] = field(default_factory=dict)
    signals: Dict[int, List[dict]] = field(default_factory=dict)
    center_marks: Dict[int, List[List[dict]]] = field(default_factory=dict)   # per lane section; [] keeps the design marks
    passing: Dict[int, Tuple[np.ndarray, np.ndarray]] = field(default_factory=dict)
    stats: Dict[int, Dict[str, float]] = field(default_factory=dict)
