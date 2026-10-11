"""Terrain realism: geomorphometric statistics with known ranges for real landscapes.

Drainage metrics (Flint's slope-area law, Hack's law, Horton's bifurcation ratio) run on the D8 tree of
hydro.priority_flood; the surface metrics (power spectrum, hypsometry, slope, curvature, pits, aspect)
on the height grid. A real DEM (dem.load_dem) is scored the same way (compare_terrains).
"""
from __future__ import annotations

import math

import numpy as np
from scipy import ndimage, stats

from .base import Terrain
from .hydro import flow_accumulation, priority_flood

# typical ranges of real landscapes (literature values)
REALISM_RANGES = {
    "flint_theta": (0.35, 0.65),         # channel concavity, S ~ A^-theta (Flint 1974; Whipple 2004)
    "hack_h": (0.5, 0.7),                # L ~ A^h (Hack 1957)
    "horton_rb": (3.0, 5.0),             # bifurcation ratio (Horton 1945; Strahler 1957)
    "psd_beta": (2.5, 4.0),              # 2-D radial spectrum P ~ k^-beta = k^-(2H+2), Hurst H ~ 0.3-0.9
    "hypsometric_integral": (0.3, 0.6),  # (mean - min) / relief (Strahler 1952)
    "pit_fraction": (0.0, 0.01),         # closed depressions are rare outside karst / glacial terrain
    "aspect_bias": (0.0, 0.3),           # resultant length of slope directions (0 = isotropic)
}


def _fit_loglog(x, y, bins=12, min_count=5):
    """Slope of log y vs log x, fitted to the per-bin medians (robust to the scatter of single cells)."""
    ok = (x > 0) & (y > 0)
    lx, ly = np.log10(x[ok]), np.log10(y[ok])
    if lx.size < 2 * min_count or np.ptp(lx) < 0.5:
        return float("nan")
    edges = np.linspace(lx.min(), lx.max(), bins + 1)
    idx = np.clip(np.digitize(lx, edges) - 1, 0, bins - 1)
    px, py = [], []
    for b in range(bins):
        m = idx == b
        if m.sum() >= min_count:
            px.append(np.median(lx[m]))
            py.append(np.median(ly[m]))
    return float(np.polyfit(px, py, 1)[0]) if len(px) >= 3 else float("nan")


def _drainage(h, cell, channel_area_km2, reach_m):
    """Flint theta, Hack h and Horton Rb from one carved priority flood (the D8 tree; slopes use the raw `h`)."""
    ny, nx = h.shape
    _, recv, order = priority_flood(h, carve=True)
    area = flow_accumulation(recv, order, h.size) * cell ** 2 / 1e6          # km2
    has = recv >= 0
    k = np.flatnonzero(has)
    di = np.abs(k // nx - recv[k] // nx)
    dj = np.abs(k % nx - recv[k] % nx)
    dist = np.zeros(h.size)
    dist[k] = np.where((di + dj) == 2, math.sqrt(2.0), 1.0) * cell
    chan = (area >= channel_area_km2) & has

    # channel slope over a reach downstream (single-cell drops are mostly noise and breach flats)
    cur, run = np.arange(h.size), np.zeros(h.size)
    for _ in range(max(1, int(round(reach_m / cell)))):
        run += dist[cur]
        cur = np.where(recv[cur] >= 0, recv[cur], cur)
    hf = h.ravel()
    slope = np.where(run > 0, (hf - hf[cur]) / np.maximum(run, 1e-9), 0.0)
    theta = -_fit_loglog(area[chan & (slope > 1e-4)], slope[chan & (slope > 1e-4)])

    # longest upstream flow length, and Strahler order on the channel network (upstream cells first)
    L = np.zeros(h.size)
    mx, cnt = np.zeros(h.size, np.int32), np.zeros(h.size, np.int32)
    w = np.zeros(h.size, np.int32)
    recv_l, dist_l, chan_l = recv.tolist(), dist.tolist(), chan.tolist()
    Ll, mxl, cntl, wl = L.tolist(), mx.tolist(), cnt.tolist(), w.tolist()
    for c in reversed(order):
        r = recv_l[c]
        if r < 0:
            continue
        d = Ll[c] + dist_l[c]
        if d > Ll[r]:
            Ll[r] = d
        if chan_l[c]:
            o = 1 if mxl[c] == 0 else (mxl[c] + 1 if cntl[c] >= 2 else mxl[c])
            wl[c] = o
            if chan_l[r]:
                if o > mxl[r]:
                    mxl[r], cntl[r] = o, 1
                elif o == mxl[r]:
                    cntl[r] += 1
    L, w = np.array(Ll), np.array(wl)
    hack = _fit_loglog(area[chan], L[chan] / 1000.0)

    # a segment ends where the next cell downstream has another order or leaves the network
    nxt = np.where(has, w[np.maximum(recv, 0)], -1)
    ends = chan & (w > 0) & (nxt != w)
    counts = np.bincount(w[ends], minlength=2)[1:]
    ratios = [counts[i] / counts[i + 1] for i in range(len(counts) - 1) if counts[i + 1] >= 2]
    rb = float(np.exp(np.mean(np.log(ratios)))) if ratios else float("nan")
    return theta, hack, rb, int(counts.size)


def _psd_beta(h, cell):
    """-slope of the radially averaged power spectrum of the plane-detrended, Hann-windowed grid."""
    ny, nx = h.shape
    yy, xx = np.mgrid[:ny, :nx]
    A = np.column_stack([xx.ravel(), yy.ravel(), np.ones(h.size)])
    res = h.ravel() - A @ np.linalg.lstsq(A, h.ravel(), rcond=None)[0]
    win = np.outer(np.hanning(ny), np.hanning(nx))
    P = np.abs(np.fft.fftshift(np.fft.fft2(res.reshape(ny, nx) * win))) ** 2
    fy = np.fft.fftshift(np.fft.fftfreq(ny, cell))
    fx = np.fft.fftshift(np.fft.fftfreq(nx, cell))
    f = np.hypot(*np.meshgrid(fx, fy))
    size = min(nx, ny) * cell
    df = 1.0 / size
    kbin = np.rint(f / df).astype(int)
    pw = np.bincount(kbin.ravel(), P.ravel()) / np.maximum(np.bincount(kbin.ravel()), 1)
    fk = np.arange(pw.size) * df
    band = (fk >= 4.0 / size) & (fk <= 1.0 / (4.0 * cell)) & (pw > 0)
    if band.sum() < 3:
        return float("nan")
    return float(-np.polyfit(np.log10(fk[band]), np.log10(pw[band]), 1)[0])


def _slope(h, cell):
    gy, gx = np.gradient(h, cell)
    return gx, gy, np.hypot(gx, gy)


def terrain_realism(terrain: Terrain, channel_area_km2: float = 0.05, reach_m: float = 100.0) -> dict:
    """Realism statistics of the raw (unconformed) terrain; see REALISM_RANGES for the real-terrain ranges.

    The drainage fits need a few decades of drainage area: below ~3 km tiles theta and h get noisy.
    """
    h = np.asarray(terrain.original, float)
    cell = terrain.cell
    theta, hack, rb, max_order = _drainage(h, cell, channel_area_km2, reach_m)
    gx, gy, s = _slope(h, cell)
    relief = float(np.ptp(h))
    filled, _, _ = priority_flood(h)
    steep = s > 0.01
    aspect = (math.hypot(float((gx[steep] / s[steep]).mean()), float((gy[steep] / s[steep]).mean()))
              if steep.any() else 0.0)

    def r(v, n=3):
        return None if v is None or not np.isfinite(v) else round(float(v), n)
    return {
        "flint_theta": r(theta), "hack_h": r(hack), "horton_rb": r(rb), "strahler_max_order": max_order,
        "psd_beta": r(_psd_beta(h, cell)),
        "hypsometric_integral": r((h.mean() - h.min()) / relief if relief > 0 else float("nan")),
        "slope": {"mean": r(s.mean()), "p50": r(np.median(s)), "p90": r(np.percentile(s, 90)),
                  "frac_over_30deg": r((s > math.tan(math.radians(30))).mean(), 4)},
        "curvature_skew": r(stats.skew(ndimage.laplace(h).ravel() / cell ** 2)),
        "pit_fraction": r((filled - h > 0.1).mean(), 4),
        "aspect_bias": r(aspect),
        "relief_m": r(relief, 1),
    }


def realism_summary(m: dict) -> dict:
    """How many of the metrics with a real-terrain range fall inside it."""
    checked = [k for k in REALISM_RANGES if m.get(k) is not None]
    out = [k for k in checked if not REALISM_RANGES[k][0] <= m[k] <= REALISM_RANGES[k][1]]
    return {"in_range": len(checked) - len(out), "checked": len(checked), "out_of_range": out}


def _hypsometric_curve(h, n=101):
    q = np.quantile(h, np.linspace(0, 1, n))
    return (q - q[0]) / max(q[-1] - q[0], 1e-9)


def compare_terrains(gen: Terrain, ref: Terrain, n_slope=20000) -> dict:
    """Metrics of a generated and a reference terrain side by side, plus distribution distances:
    the Kolmogorov-Smirnov statistic of their slopes and the mean gap of their hypsometric curves."""
    def slopes(t):
        s = _slope(np.asarray(t.original, float), t.cell)[2].ravel()
        return s if s.size <= n_slope else s[np.random.default_rng(0).choice(s.size, n_slope, replace=False)]
    mg, mr = terrain_realism(gen), terrain_realism(ref)
    hg, hr = (_hypsometric_curve(np.asarray(t.original, float)) for t in (gen, ref))
    return {"generated": {**mg, "summary": realism_summary(mg)}, "reference": {**mr, "summary": realism_summary(mr)},
            "slope_ks": round(float(stats.ks_2samp(slopes(gen), slopes(ref)).statistic), 4),
            "hypsometric_l1": round(float(np.abs(hg - hr).mean()), 4)}
