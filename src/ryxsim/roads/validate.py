"""Validation: independent semantic checks of a written .xodr.

The semantic checker re-parses the written .xodr and evaluates geometry with its
own code (adaptive quadrature for clothoids), so it does not share bugs with the
generator's evaluation.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from collections import defaultdict

import numpy as np
from scipy.integrate import quad

POS_TOL, HDG_TOL, K_TOL, Z_TOL, DZ_TOL, W_TOL = 1e-3, 1e-6, 1e-6, 1e-4, 1e-5, 1e-4


def _fl(e, k, d=0.0):
    return float(e.get(k, d))


def geom_eval(ge):
    """(start pose, end pose, k_start, k_end) evaluated independently."""
    x, y, h, L = _fl(ge, "x"), _fl(ge, "y"), _fl(ge, "hdg"), _fl(ge, "length")
    ch = list(ge)[0]
    if ch.tag == "line":
        return (x, y, h), (x + L * math.cos(h), y + L * math.sin(h), h), 0.0, 0.0
    if ch.tag == "arc":
        k = _fl(ch, "curvature")
        h2 = h + k * L
        if abs(k) < 1e-12:
            return (x, y, h), (x + L * math.cos(h), y + L * math.sin(h), h), k, k
        return (x, y, h), (x + (math.sin(h2) - math.sin(h)) / k, y - (math.cos(h2) - math.cos(h)) / k, h2), k, k
    if ch.tag == "spiral":
        k0, k1 = _fl(ch, "curvStart"), _fl(ch, "curvEnd")
        dk = (k1 - k0) / L
        th = lambda t: h + k0 * t + 0.5 * dk * t * t
        ex = x + quad(lambda t: math.cos(th(t)), 0, L, epsabs=1e-10, limit=200)[0]
        ey = y + quad(lambda t: math.sin(th(t)), 0, L, epsabs=1e-10, limit=200)[0]
        return (x, y, h), (ex, ey, th(L)), k0, k1
    if ch.tag == "paramPoly3":
        cu = [_fl(ch, k) for k in ("aU", "bU", "cU", "dU")]
        cv = [_fl(ch, k) for k in ("aV", "bV", "cV", "dV")]
        u1, v1 = sum(cu), sum(cv)
        du0, dv0 = cu[1], cv[1]
        du1, dv1 = cu[1] + 2 * cu[2] + 3 * cu[3], cv[1] + 2 * cv[2] + 3 * cv[3]
        c, s = math.cos(h), math.sin(h)
        ex, ey = x + c * u1 - s * v1, y + s * u1 + c * v1
        kk = lambda du, dv, ddu, ddv: (du * ddv - dv * ddu) / max((du * du + dv * dv) ** 1.5, 1e-12)
        k0 = kk(du0, dv0, 2 * cu[2], 2 * cv[2])
        k1 = kk(du1, dv1, 2 * cu[2] + 6 * cu[3], 2 * cv[2] + 6 * cv[3])
        return (x + c * cu[0] - s * cv[0], y + s * cu[0] + c * cv[0], h + math.atan2(dv0, du0)), \
               (ex, ey, h + math.atan2(dv1, du1)), k0, k1
    raise ValueError(ch.tag)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def poly_eval(recs, s, sk="s"):
    r = max((e for e in recs if _fl(e, sk) <= s + 1e-9), key=lambda e: _fl(e, sk), default=recs[0])
    d = s - _fl(r, sk)
    a, b, c, dd = (_fl(r, k) for k in "abcd")
    return a + b * d + c * d * d + dd * d ** 3, b + 2 * c * d + 3 * dd * d * d


class Check:
    def __init__(self):
        self.items = defaultdict(lambda: {"checked": 0, "failed": 0, "worst": 0.0, "examples": []})

    def add(self, name, value, tol, where=""):
        it = self.items[name]
        it["checked"] += 1
        it["worst"] = max(it["worst"], float(value))
        if value > tol:
            it["failed"] += 1
            if len(it["examples"]) < 5:
                it["examples"].append(f"{where}: {value:.3g}")

    def summary(self):
        return {k: dict(v) for k, v in self.items.items()}


def semantic_check(path):
    root = ET.parse(path).getroot()
    roads = {r.get("id"): r for r in root.findall("road")}
    juncs = {j.get("id"): j for j in root.findall("junction")}
    C = Check()
    ends = {}
    for rid, r in roads.items():
        geoms = r.find("planView").findall("geometry")
        ev = [geom_eval(g) for g in geoms]
        is_pp = [list(g)[0].tag == "paramPoly3" for g in geoms]
        for i in range(len(geoms) - 1):
            (_, e, _, k1), (st, _, k0, _) = ev[i], ev[i + 1]
            C.add("planView position continuity [m]", math.hypot(e[0] - st[0], e[1] - st[1]), POS_TOL, f"road {rid} geom {i}")
            C.add("planView heading continuity [rad]", abs(wrap(e[2] - st[2])), HDG_TOL, f"road {rid} geom {i}")
            if not (is_pp[i] or is_pp[i + 1]):
                C.add("planView curvature continuity (G2) [1/m]", abs(k1 - k0), K_TOL, f"road {rid} geom {i}")
            C.add("geometry s consistency [m]", abs(_fl(geoms[i + 1], "s") - _fl(geoms[i], "s") - _fl(geoms[i], "length")), 1e-6, f"road {rid}")
        tot = _fl(geoms[-1], "s") + _fl(geoms[-1], "length")
        C.add("road length = sum of geometries [m]", abs(tot - _fl(r, "length")), 1e-6, f"road {rid}")
        L = _fl(r, "length")
        el = r.find("elevationProfile").findall("elevation")
        for a, b in zip(el[:-1], el[1:]):
            sb = _fl(b, "s")
            za, ga = poly_eval([a], sb)
            zb, gb = _fl(b, "a"), _fl(b, "b")
            C.add("elevation C0 [m]", abs(za - zb), Z_TOL, f"road {rid} s={sb:.1f}")
            C.add("elevation C1 [-]", abs(ga - gb), DZ_TOL, f"road {rid} s={sb:.1f}")
        se = r.find("lateralProfile").findall("superelevation")
        for a, b in zip(se[:-1], se[1:]):
            sb = _fl(b, "s")
            C.add("superelevation C0 [rad]", abs(poly_eval([a], sb)[0] - _fl(b, "a")), 1e-6, f"road {rid} s={sb:.1f}")
        secs = r.find("lanes").findall("laneSection")
        lanes_by_sec = []
        for k, sec in enumerate(secs):
            s0 = _fl(sec, "s")
            s1 = _fl(secs[k + 1], "s") if k + 1 < len(secs) else L
            d = {}
            for ln in sec.iter("lane"):
                lid = int(ln.get("id"))
                ws = ln.findall("width")
                for a, b in zip(ws[:-1], ws[1:]):
                    sb = _fl(b, "sOffset")
                    C.add("lane width continuity [m]", abs(poly_eval([a], sb, "sOffset")[0] - _fl(b, "a")), W_TOL, f"road {rid} lane {lid}")
                if ws:
                    d[lid] = (ln, poly_eval(ws, 0.0, "sOffset")[0], poly_eval(ws, s1 - s0, "sOffset")[0])
                    C.add("lane width non-negative", -min(0.0, min(poly_eval(ws, q, "sOffset")[0] for q in np.linspace(0, s1 - s0, 9))), 1e-6, f"road {rid} lane {lid}")
            lanes_by_sec.append(d)
        for k in range(len(secs) - 1):
            for lid, (ln, _, w_end) in lanes_by_sec[k].items():
                su = ln.find("link/successor")
                if su is not None:
                    tgt = lanes_by_sec[k + 1].get(int(su.get("id")))
                    C.add("lane link target exists", 0.0 if tgt else 1.0, 0.5, f"road {rid} lane {lid}")
                    if tgt:
                        C.add("lane width continuity across sections [m]", abs(w_end - tgt[1]), W_TOL, f"road {rid} lane {lid}")
        z0, g0 = poly_eval(el, 0.0)
        z1, g1 = poly_eval(el, L)
        ends[rid] = {"start": (ev[0][0], z0, g0), "end": (ev[-1][1], z1, g1), "lanes0": lanes_by_sec[0], "lanes1": lanes_by_sec[-1]}
    for rid, r in roads.items():
        link = r.find("link")
        if link is None:
            continue
        for tag in ("predecessor", "successor"):
            e = link.find(tag)
            if e is None:
                continue
            if e.get("elementType") == "junction":
                J = juncs.get(e.get("elementId"))
                C.add("junction link target exists", 0.0 if J is not None else 1.0, 0.5, f"road {rid}")
                if J is not None:
                    has = any(c.get("incomingRoad") == rid for c in J.findall("connection"))
                    C.add("approach road is incoming road of its junction", 0.0 if has else 1.0, 0.5, f"road {rid}")
                continue
            other = e.get("elementId")
            C.add("road link target exists", 0.0 if other in ends else 1.0, 0.5, f"road {rid}")
            if other not in ends:
                continue
            cp = e.get("contactPoint")
            (px, py, ph), pz, pg = ends[other][cp]
            mine = ends[rid]["start" if tag == "predecessor" else "end"]
            (mx, my, mh), mz, mg = mine
            same_dir = (tag == "predecessor" and cp == "end") or (tag == "successor" and cp == "start")
            C.add("linked road position match [m]", math.hypot(px - mx, py - my), 0.01, f"road {rid} {tag}")
            C.add("linked road heading match [rad]", abs(wrap(mh - ph - (0 if same_dir else math.pi))), 1e-4, f"road {rid} {tag}")
            C.add("linked road elevation match [m]", abs(pz - mz), 1e-3, f"road {rid} {tag}")
            C.add("linked road grade match [-]", abs(mg - (pg if same_dir else -pg)), 1e-4, f"road {rid} {tag}")
    for jid, J in juncs.items():
        for c in J.findall("connection"):
            inc, con = c.get("incomingRoad"), c.get("connectingRoad")
            ok = inc in roads and con in roads and roads[con].get("junction") == jid
            C.add("junction connection references valid", 0.0 if ok else 1.0, 0.5, f"junction {jid}")
            if not ok:
                continue
            cr = roads[con]
            cp = cr.find("link/predecessor").get("contactPoint")
            lanes = ends[inc]["lanes0" if cp == "start" else "lanes1"]
            for ll in c.findall("laneLink"):
                good = int(ll.get("from")) in lanes and int(ll.get("to")) in ends[con]["lanes0"]
                C.add("junction laneLink lanes exist", 0.0 if good else 1.0, 0.5, f"junction {jid}")
    return C.summary(), {"roads": len(roads), "junctions": len(juncs),
                         "connecting_roads": sum(r.get("junction") != "-1" for r in roads.values())}


def check_guardrails(roads, paved, step=1.0):
    """Guardrails must stay off the pavement: outside their own road's paved lanes and off every other road.

    `paved` is a furniture.PavedIndex over all roads (incl. connecting roads). Values are the depth [m]
    a rail reaches into its own pavement and the length [m] of rail lying on other roads.
    """
    from .furniture import rail_t
    C = Check()
    for r in roads:
        for o in r.objects:
            if o["kind"] != "barrier":
                continue
            s = np.append(np.arange(o["s"], o["s"] + o["length"], step), o["s"] + o["length"])
            t = rail_t(o, s)
            left, right = r.extents(s, paved_only=True)
            depth = np.where(t >= 0, left - t, right + t)
            where = f"road {r.id} barrier {o['id']}"
            C.add("guardrail inside own pavement [m]", max(0.0, float(depth.max())), 0.0, where)
            x, y = r.ref.offset_xy(s, t)
            on, hit = paved.covered(x, y, exclude=r.id)
            C.add("guardrail on other roads [m]", float(on.sum()) * step, 0.0,
                  where + (f" (roads {sorted(hit)})" if hit else ""))
    return C.summary()


def check_delineators(roads, paved):
    """Delineator posts must stand off the pavement: outside their own road's paved lanes and off every
    other road. Values are the depth [m] into the own pavement and the number of posts on other roads."""
    C = Check()
    for r in roads:
        for o in r.objects:
            if o["kind"] != "delineator":
                continue
            left, right = r.extents([o["s"]], paved_only=True)
            depth = left[0] - o["t"] if o["t"] >= 0 else right[0] + o["t"]
            where = f"road {r.id} delineator {o['id']} at s={o['s']:.0f}"
            C.add("delineator inside own pavement [m]", max(0.0, float(depth)), 0.0, where)
            x, y = r.ref.offset_xy(np.array([o["s"]]), np.array([o["t"]]))
            on, hit = paved.covered(x, y, exclude=r.id)
            C.add("delineator on other roads", float(on.sum()), 0.0, where + (f" (roads {sorted(hit)})" if hit else ""))
    return C.summary()
