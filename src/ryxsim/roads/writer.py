"""Stage 11 - ASAM OpenDRIVE 1.8 XML writer."""
from __future__ import annotations

import xml.etree.ElementTree as ET
from typing import List

from .model import Junction, Road
from ..config import GeoConfig


def f(v) -> str:
    v = float(v)
    if abs(v) < 1e-14:
        v = 0.0
    return format(v, ".12g")


def _attrs(el, d):
    for k, v in d.items():
        if v is None:
            continue
        el.set(k, f(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else str(v))
    return el


def _poly(parent, tag, recs, sname="s"):
    for r in recs:
        ET.SubElement(parent, tag, {sname: f(r[0]), "a": f(r[1]), "b": f(r[2]), "c": f(r[3]), "d": f(r[4])})


def _lane(parent, ln):
    el = ET.SubElement(parent, "lane", {"id": str(ln.id), "type": ln.type, "level": "false"})
    if ln.pred is not None or ln.succ is not None:
        link = ET.SubElement(el, "link")
        if ln.pred is not None:
            ET.SubElement(link, "predecessor", {"id": str(ln.pred)})
        if ln.succ is not None:
            ET.SubElement(link, "successor", {"id": str(ln.succ)})
    _poly(el, "width", ln.widths, "sOffset")
    for m in ln.marks:
        _attrs(ET.SubElement(el, "roadMark"), m)


def road_element(root, r: Road, country: str):
    el = ET.SubElement(root, "road", {"name": r.name, "id": str(r.id), "length": f(r.length),
                                      "junction": str(r.junction_id), "rule": "RHT"})
    if r.pred or r.succ:
        link = ET.SubElement(el, "link")
        for tag, d in (("predecessor", r.pred), ("successor", r.succ)):
            if d:
                _attrs(ET.SubElement(link, tag), d)
    tp = ET.SubElement(el, "type", {"s": "0", "type": "rural", "country": country})
    ET.SubElement(tp, "speed", {"max": f(r.cls.design_speed), "unit": "km/h"})
    pv = ET.SubElement(el, "planView")
    for g in r.ref.geoms:
        ge = ET.SubElement(pv, "geometry", {"s": f(g.s), "x": f(g.x), "y": f(g.y), "hdg": f(g.hdg), "length": f(g.length)})
        if g.kind == "line":
            ET.SubElement(ge, "line")
        elif g.kind == "arc":
            ET.SubElement(ge, "arc", {"curvature": f(g.k)})
        elif g.kind == "spiral":
            ET.SubElement(ge, "spiral", {"curvStart": f(g.k0), "curvEnd": f(g.k1)})
        else:
            cu, cv = g.cu, g.cv
            ET.SubElement(ge, "paramPoly3", {"aU": f(cu[0]), "bU": f(cu[1]), "cU": f(cu[2]), "dU": f(cu[3]),
                                             "aV": f(cv[0]), "bV": f(cv[1]), "cV": f(cv[2]), "dV": f(cv[3]),
                                             "pRange": "normalized"})
    _poly(ET.SubElement(el, "elevationProfile"), "elevation", r.elev.records)
    lp = ET.SubElement(el, "lateralProfile")
    _poly(lp, "superelevation", r.superelev.records)
    lanes = ET.SubElement(el, "lanes")
    for sec in r.sections:
        se = ET.SubElement(lanes, "laneSection", {"s": f(sec.s)})
        if sec.left:
            left = ET.SubElement(se, "left")
            for ln in sorted(sec.left, key=lambda l: -l.id):
                _lane(left, ln)
        c = ET.SubElement(ET.SubElement(se, "center"), "lane", {"id": "0", "type": "none", "level": "false"})
        for m in sec.center_marks:
            _attrs(ET.SubElement(c, "roadMark"), m)
        if sec.right:
            right = ET.SubElement(se, "right")
            for ln in sorted(sec.right, key=lambda l: -l.id):
                _lane(right, ln)
    objs = [o for o in r.objects if o["kind"] != "tree"]   # trees are visual-only (preview / mesh export)
    if objs or r.bridges or r.tunnels:
        ob = ET.SubElement(el, "objects")
        for o in objs:
            barrier = o["kind"] == "barrier"
            e = _attrs(ET.SubElement(ob, "object"), {
                "id": o["id"], "name": o["name"], "type": "barrier" if barrier else "pole",
                "s": o["s"], "t": o["t"], "zOffset": 0.0, "height": o["height"], "orientation": "none",
                "length": None if not barrier else o["length"]})
            if o.get("length") is None:      # single pole (delineator post)
                continue
            knots = o.get("t_knots") or [(o["s"], o["t"]), (o["s"] + o["length"], o["t"])]
            for (s0, t0), (s1, t1) in zip(knots[:-1], knots[1:]):   # piecewise-linear lateral course
                _attrs(ET.SubElement(e, "repeat"), {
                    "s": s0, "length": s1 - s0, "distance": o.get("distance", 0.0),
                    "tStart": t0, "tEnd": t1, "heightStart": o["height"], "heightEnd": o["height"],
                    "zOffsetStart": 0.0, "zOffsetEnd": 0.0})
        for k, (a, b) in enumerate(r.tunnels):
            _attrs(ET.SubElement(ob, "tunnel"), {"id": f"{r.id}{k:02d}91", "name": "tunnel", "s": a,
                                                 "length": b - a, "type": "standard", "lighting": 1, "daylight": 0})
        for k, (a, b) in enumerate(r.bridges):
            _attrs(ET.SubElement(ob, "bridge"), {"id": f"{r.id}{k:02d}92", "name": "bridge", "s": a,
                                                 "length": b - a, "type": "concrete"})
    if r.signals:
        sg = ET.SubElement(el, "signals")
        for s in r.signals:
            _attrs(ET.SubElement(sg, "signal"), {
                "s": s["s"], "t": s["t"], "id": s["id"], "name": s["name"], "dynamic": "no",
                "orientation": s["orientation"], "zOffset": 1.5, "country": country, "type": s["type"],
                "subtype": s["subtype"], "value": s.get("value"), "unit": s.get("unit"),
                "height": 0.8, "width": 0.8, "hOffset": 0.0})


def write_xodr(path, roads: List[Road], junctions: List[Junction], geo: GeoConfig, size: float, name="ryxsim",
               crs: str | None = None, origin=(0.0, 0.0)):
    """The .xodr of a `size` m tile; `geo` gives the country. A real DEM's `crs` (WKT) becomes the geoReference,
    with `origin` (its coordinates of the .xodr (0, 0)) as the header offset; a synthetic tile has neither."""
    root = ET.Element("OpenDRIVE")
    hdr = ET.SubElement(root, "header", {
        "revMajor": "1", "revMinor": "8", "name": name, "version": "1.0",
        "north": f(size), "south": "0", "east": f(size),
        "west": "0", "vendor": "ryxsim"})
    if crs:
        from rasterio.crs import CRS

        proj = CRS.from_wkt(crs).to_dict()      # PROJ string; flags (no_defs) map to True
        ET.SubElement(hdr, "geoReference").text = " ".join(f"+{k}" if v is True else f"+{k}={v}"
                                                           for k, v in proj.items())
        ET.SubElement(hdr, "offset", {"x": f(origin[0]), "y": f(origin[1]), "z": "0", "hdg": "0"})
    for r in roads:
        road_element(root, r, geo.country)
    for J in junctions:
        je = ET.SubElement(root, "junction", {"id": str(J.id), "name": J.name, "type": "default"})
        for c in J.connections:
            ce = ET.SubElement(je, "connection", {"id": str(c.id), "incomingRoad": str(c.incoming),
                                                  "connectingRoad": str(c.connecting), "contactPoint": c.contact})
            for a, b in c.lane_links:
                ET.SubElement(ce, "laneLink", {"from": str(a), "to": str(b)})
    tree = ET.ElementTree(root)
    ET.indent(tree, "  ")
    tree.write(path, encoding="utf-8", xml_declaration=True)
