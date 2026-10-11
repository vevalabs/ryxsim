"""OpenDRIVE planView primitives and a reference line made of them.

Every primitive evaluates vectorised: eval(ds) -> (x, y, hdg) for an array of
local offsets ds in [0, length].
"""
from __future__ import annotations

import math
from typing import List, Sequence

import numpy as np

_GL_X, _GL_W = np.polynomial.legendre.leggauss(24)


def wrap_angle(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


class Geometry:
    kind = "base"

    def __init__(self, s: float, x: float, y: float, hdg: float, length: float):
        self.s, self.x, self.y, self.hdg, self.length = float(s), float(x), float(y), float(hdg), float(length)

    def eval(self, ds):
        raise NotImplementedError

    def curvature(self, ds):
        raise NotImplementedError

    @property
    def end(self):
        x, y, h = self.eval(np.array([self.length]))
        return float(x[0]), float(y[0]), float(h[0])

    @property
    def k_start(self) -> float:
        return float(self.curvature(np.array([0.0]))[0])

    @property
    def k_end(self) -> float:
        return float(self.curvature(np.array([self.length]))[0])


class Line(Geometry):
    kind = "line"

    def eval(self, ds):
        ds = np.asarray(ds, float)
        return (self.x + ds * math.cos(self.hdg), self.y + ds * math.sin(self.hdg),
                np.full_like(ds, self.hdg))

    def curvature(self, ds):
        return np.zeros_like(np.asarray(ds, float))


class Arc(Geometry):
    kind = "arc"

    def __init__(self, s, x, y, hdg, length, k):
        super().__init__(s, x, y, hdg, length)
        self.k = float(k)

    def eval(self, ds):
        ds = np.asarray(ds, float)
        k = self.k
        h = self.hdg + k * ds
        if abs(k) < 1e-12:
            return self.x + ds * math.cos(self.hdg), self.y + ds * math.sin(self.hdg), h
        return (self.x + (np.sin(h) - math.sin(self.hdg)) / k,
                self.y - (np.cos(h) - math.cos(self.hdg)) / k, h)

    def curvature(self, ds):
        return np.full_like(np.asarray(ds, float), self.k)


class Spiral(Geometry):
    """Clothoid with curvature varying linearly from k0 to k1 over length."""
    kind = "spiral"

    def __init__(self, s, x, y, hdg, length, k0, k1):
        super().__init__(s, x, y, hdg, length)
        self.k0, self.k1 = float(k0), float(k1)
        self.dk = (self.k1 - self.k0) / self.length

    def _theta(self, t):
        return self.hdg + self.k0 * t + 0.5 * self.dk * t * t

    def eval(self, ds):
        ds = np.atleast_1d(np.asarray(ds, float))
        t = 0.5 * ds[:, None] * (_GL_X[None, :] + 1.0)
        w = 0.5 * ds[:, None] * _GL_W[None, :]
        th = self._theta(t)
        x = self.x + np.sum(w * np.cos(th), axis=1)
        y = self.y + np.sum(w * np.sin(th), axis=1)
        return x, y, self._theta(ds)

    def curvature(self, ds):
        return self.k0 + self.dk * np.asarray(ds, float)


class ParamPoly3(Geometry):
    """Cubic parametric curve in the local (u, v) frame, pRange='normalized'."""
    kind = "paramPoly3"

    def __init__(self, s, x, y, hdg, coeffs: Sequence[float]):
        self.cu = np.array(coeffs[:4], float)
        self.cv = np.array(coeffs[4:], float)
        p = np.linspace(0.0, 1.0, 2001)
        du, dv = self._d1(p)
        speed = np.hypot(du, dv)
        cum = np.concatenate([[0.0], np.cumsum(0.5 * (speed[1:] + speed[:-1]) * np.diff(p))])
        self._p, self._cum = p, cum
        super().__init__(s, x, y, hdg, float(cum[-1]))

    def _uv(self, p):
        a, b, c, d = self.cu
        e, f, g, h = self.cv
        return a + b * p + c * p ** 2 + d * p ** 3, e + f * p + g * p ** 2 + h * p ** 3

    def _d1(self, p):
        _, b, c, d = self.cu
        _, f, g, h = self.cv
        return b + 2 * c * p + 3 * d * p ** 2, f + 2 * g * p + 3 * h * p ** 2

    def _d2(self, p):
        return 2 * self.cu[2] + 6 * self.cu[3] * p, 2 * self.cv[2] + 6 * self.cv[3] * p

    def p_of(self, ds):
        return np.interp(np.asarray(ds, float), self._cum, self._p)

    def eval(self, ds):
        p = self.p_of(ds)
        u, v = self._uv(p)
        du, dv = self._d1(p)
        c, s = math.cos(self.hdg), math.sin(self.hdg)
        return self.x + c * u - s * v, self.y + s * u + c * v, self.hdg + np.arctan2(dv, du)

    def curvature(self, ds):
        p = self.p_of(ds)
        du, dv = self._d1(p)
        ddu, ddv = self._d2(p)
        return (du * ddv - dv * ddu) / np.maximum(np.hypot(du, dv) ** 3, 1e-12)

    @property
    def coeffs(self):
        return list(self.cu) + list(self.cv)


def hermite_param_poly3(s: float, p0, h0: float, p1, h1: float) -> ParamPoly3:
    """paramPoly3 joining two poses with matched heading (G1) at both ends.

    The tangent magnitude approximates a circular arc for the turning angle.
    """
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    dist = math.hypot(dx, dy)
    theta = abs(float(wrap_angle(h1 - h0)))
    m = dist if theta < 1e-3 else dist * 2.0 * math.tan(theta / 4.0) / math.sin(theta / 2.0)
    c, sn = math.cos(h0), math.sin(h0)
    # end point and end tangent in the local frame of the start pose
    u1, v1 = c * dx + sn * dy, -sn * dx + c * dy
    lh = float(wrap_angle(h1 - h0))
    m0 = np.array([m, 0.0])
    m1 = np.array([m * math.cos(lh), m * math.sin(lh)])
    P1 = np.array([u1, v1])
    b = m0
    cc = 3 * P1 - 2 * m0 - m1
    d = -2 * P1 + m0 + m1
    return ParamPoly3(s, p0[0], p0[1], h0, [0.0, b[0], cc[0], d[0], 0.0, b[1], cc[1], d[1]])


class ReferenceLine:
    def __init__(self, geoms: List[Geometry]):
        self.geoms = geoms
        self.s0 = np.array([g.s for g in geoms])
        self.length = float(geoms[-1].s + geoms[-1].length)

    def _dispatch(self, s, fn):
        s = np.clip(np.atleast_1d(np.asarray(s, float)), 0.0, self.length)
        idx = np.clip(np.searchsorted(self.s0, s, side="right") - 1, 0, len(self.geoms) - 1)
        outs = None
        for i in np.unique(idx):
            m = idx == i
            g = self.geoms[i]
            res = fn(g, np.clip(s[m] - g.s, 0.0, g.length))
            res = res if isinstance(res, tuple) else (res,)
            if outs is None:
                outs = [np.empty_like(s) for _ in res]
            for o, r in zip(outs, res):
                o[m] = r
        return outs

    def eval(self, s):
        x, y, h = self._dispatch(s, lambda g, d: g.eval(d))
        return x, y, h

    def curvature(self, s):
        return self._dispatch(s, lambda g, d: g.curvature(d))[0]

    def offset_xy(self, s, t):
        x, y, h = self.eval(s)
        return x - np.asarray(t) * np.sin(h), y + np.asarray(t) * np.cos(h)

    def sample(self, step: float = 1.0):
        n = max(2, int(math.ceil(self.length / step)) + 1)
        return np.linspace(0.0, self.length, n)
