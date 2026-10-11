"""End-to-end generation pipeline.

 1 terrain        ../terraform/     (synthesized inside generate, or loaded: terraform/pipeline.py writes it
                                    on its own for `ryxsim terraform`)
   realism        ../terraform/metrics.py (geomorphometric statistics of the raw terrain, in the report)
 2 settlements    settlements.py
 3 network        network.py, routing.py
 4 design         alignment.py, profile.py, crosssection.py, conform.detect_structures
 5 junctions      junctions.py
 6 ground         conform.py        (a conformed copy of the terrain)
 7 furniture      furniture.py      (a layer over the roads; furniture.furnish merges it)
 8 write xodr     writer.py
 9 validation     validate.py
10 exports        ../preview.py, ../chrono/roads.py
11 report

Everything takes one settings.Config. Stages 2-7 run through run_stages() (see STAGES): each has its own
random stream and settings sections, and its output can be cached under a hash of exactly those plus its
inputs' hashes.
"""
from __future__ import annotations

import copy
import hashlib
import json
import os
import pickle
import time
import zlib
from dataclasses import dataclass
from typing import Callable, Dict, List, Set, Tuple

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from .alignment import fit_alignment
from ..chrono.roads import write_chrono
from .conform import conform_terrain, detect_structures, keep_structure_budget, mask_to_spans, merge_spans, road_samples
from .crossings import check_crossings, grade_separate, untangle_legs
from .crosssection import build_lane_sections, build_superelevation, dual_road
from .furniture import (Ids, PavedIndex, delineators, furnish, guardrails, junction_signs, passing_marks, trees,
                        warning_signs)
from .junctions import approach_bearings, build_junctions, chain_points, junction_nodes
from .model import Furniture, Junction, Road
from .network import Network, RoadNetwork, polyline_length
from ..preview import render_plan, render_profile
from .profile import ProfileResult, design_profile
from ..config import Config
from .settlements import Settlement, place_settlements
from ..terraform import Terrain, generate_terrain, load_terrain, terrain_params
from ..terraform.metrics import realism_summary, terrain_realism
from ..terraform.pipeline import info, realism_info, terrain_info, terrain_path
from .validate import check_delineators, check_guardrails, semantic_check
from .writer import write_xodr


def scene_tag(s: Config) -> str:
    return f"rural_s{s.seed}_{s.terrain.generator}"


ROAD_VERSION = 6         # bump when the writer / exports change; stage changes bump the stage's version
ROAD_KEYS = ("seed", "settlements", "network", "design", "furniture", "geo", "roads")  # the terrain: its hash
REPORT_KEYS = ("seed", "terrain", *ROAD_KEYS[1:])     # report.json "config": enough to rebuild the scene


def road_hash(s: Config, terrain_hash: str) -> str:
    """Deterministic 16-hex id of a scene: the terrain hash plus every road generation setting."""
    params = s.to_dict(ROAD_KEYS)
    params.update(version=ROAD_VERSION, stages={st.name: st.version for st in STAGES}, terrain=terrain_hash)
    return hashlib.sha256(json.dumps(params, sort_keys=True).encode()).hexdigest()[:16]


# ------------------------------------------------------------------------------------- stages 2-7
# Each stage is a function run(cfg, rng, **inputs) -> output that leaves its inputs unchanged. It sees only the
# settings sections it declares (and the seed), and gets its own random stream, so its output is a function of
# (declared sections, seed, inputs) and can be cached under a hash of exactly those.

@dataclass
class Design:
    """Stage 4 output."""
    roads: List[Road]
    profiles: Dict[int, ProfileResult]        # by road id
    junction_nodes: Set[int]


@dataclass
class Junctions:
    """Stage 5 output: the roads (copies, linked to their junctions), connecting roads and junctions."""
    roads: List[Road]
    conn: List[Road]
    junctions: List[Junction]
    meta: Dict[int, List[Tuple[Road, str]]]   # junction id -> its approaches (road, contact point)


def settlements_stage(cfg, rng, terrain: Terrain) -> List[Settlement]:
    """Stage 2: villages, hamlets, farms and tile entry points."""
    return place_settlements(cfg, terrain, rng)


def network_stage(cfg, rng, terrain: Terrain, settlements: List[Settlement]) -> Network:
    """Stage 3: main / secondary / access road graph, routed over the terrain."""
    net = RoadNetwork(cfg, terrain, rng)
    net.build(settlements)
    return Network(net.nodes, net.chains(), net.route_log)


def design_stage(cfg, rng, terrain: Terrain, network: Network) -> Design:
    """Stage 4: one Road per network chain (alignment, profile, cross-section, structures); roads that cross
    outside a junction are then grade separated."""
    chains, nodes = network.chains, network.nodes
    jn = junction_nodes(chains)
    dirs = approach_bearings(chains, nodes, jn, cfg)
    node_xy = {n: (v.x, v.y) for n, v in nodes.items()}
    profiles, required = {}, {}
    gy, gx = np.gradient(terrain.h.astype(np.float64), terrain.cell)
    slope_grid = np.hypot(gx, gy)
    slope = lambda x, y: ndimage.map_coordinates(slope_grid, [y / terrain.cell, x / terrain.cell], order=1,
                                                 mode="nearest")

    def vertical(r: Road, c, floor=None, ceiling=None):
        """r's profile (and what follows from it: lanes, structures) within the bounds, as a function that
        applies it; None if the profile cannot keep within them."""
        js, je = c.start_node in jn, c.end_node in jn
        prof = design_profile(r.ref, terrain, c.cls, nodes[c.start_node].z if js else None,
                              nodes[c.end_node].z if je else None, js, je, cfg.design.bridge_clearance,
                              floor, ceiling)
        z = prof.profile.eval(prof.ground_s)
        over = np.zeros(len(z), bool) if floor is None else np.isfinite(floor)
        if (floor is not None and np.any(z[over] < floor[over] - 0.05)) or \
                (ceiling is not None and np.any(z > ceiling + 0.05)):
            return None

        def apply():
            r.elev = prof.profile
            r.sections, r.climb = build_lane_sections(r.ref, prof.profile, c.cls, dual_road(r.ref, slope, c.cls))
            detect_structures(r, prof, cfg)
            required[r.id] = mask_to_spans(prof.ground_s, prof.water_mask, 8.0, 12.0, r.length)
            if over.any():                  # the deck over the road below
                deck = mask_to_spans(prof.ground_s, over, 10.0, 0.0, r.length)
                r.bridges = merge_spans(r.bridges + deck)
                required[r.id] += deck
            r.stats.update({"max_grade": round(prof.max_grade, 4), "k_violations": prof.k_violations})
            profiles[r.id] = prof
        return apply

    def build(ids):
        """{road id: Road} of the chains with these road ids (chain index + 1), as `dirs` now has them."""
        prepared = chain_points(chains, nodes, dirs, cfg, only={i - 1 for i in ids})
        out = {}
        for rid in ids:
            c, (pts, ps, pe) = chains[rid - 1], prepared[rid - 1]
            if len(pts) < 2 or polyline_length(pts) < 10.0:
                continue
            al = fit_alignment(pts, c.cls, ps, pe, end_share=(0.8 if ps else 0.9, 0.8 if pe else 0.9),
                               extra_smoothing=45.0 if "coarse" in c.methods else 0.0)
            sup = build_superelevation(al.ref, c.cls)
            r = Road(rid, f"{c.cls.name}_{rid}", c.cls, al.ref, None, sup, start_node=c.start_node, end_node=c.end_node)
            ks = [abs(g.k) for g in al.ref.geoms if g.kind == "arc"]
            r.stats["min_radius"] = round(1.0 / max(ks), 1) if ks else None
            vertical(r, c)()
            r.stats["route"] = ",".join(sorted(set(c.methods)))
            out[rid] = r
        return out

    def leg(r: Road, n):
        ends = [k for k, m in (("start", r.start_node), ("end", r.end_node)) if m == n]
        return (r.id - 1, ends[0]) if len(ends) == 1 and (r.id - 1, ends[0]) in dirs else None

    built = build(range(1, len(chains) + 1))
    if not built:
        raise ValueError("no road could be built between the settlements (try another seed or more settlements)")
    untangle_legs(built, node_xy, dirs, leg, build)
    roads = [built[rid] for rid in sorted(built)]
    grade_separate(roads, node_xy, lambda r, floor, ceiling: vertical(r, chains[r.id - 1], floor, ceiling))
    keep_structure_budget(roads, profiles, required, cfg)
    profiles = {r.id: profiles[r.id] for r in roads}
    return Design(roads, profiles, jn)


def junctions_stage(cfg, rng, design: Design, network: Network) -> Junctions:
    """Stage 5: connecting roads for every junction; links copies of the design roads to them."""
    roads = copy.deepcopy(design.roads)
    junctions, conn, meta = build_junctions(roads, network.nodes, design.junction_nodes)
    return Junctions(roads, conn, junctions, meta)


def ground_stage(cfg, rng, terrain: Terrain, junctions: Junctions) -> Terrain:
    """Stage 6: copy of the terrain conformed to the roads and junctions (cut / fill slopes)."""
    j = junctions
    return conform_terrain(terrain, j.roads + j.conn, j.junctions, cfg)


def furniture_stage(cfg, rng, ground: Terrain, junctions: Junctions) -> Furniture:
    """Stage 7: passing marks, guardrails, delineators, trees and signs, as a layer over the roads."""
    roads, conn = junctions.roads, junctions.conn
    ids = Ids(1)
    samples = [np.stack(road_samples(r, 2.0)[1:3], 1) for r in roads + conn]
    road_tree = cKDTree(np.vstack(samples))
    total_len = sum(r.length for r in roads) or 1.0
    paved = PavedIndex(roads + conn)
    furn = Furniture()
    for r in roads:
        stats, passing, marks = passing_marks(r, ground, cfg)
        rails, rail_stats = guardrails(r, ground, cfg, ids, paved=paved)
        posts = delineators(r, ids, paved=paved)
        tr = trees(r, ground, cfg, rng, ids, int(cfg.furniture.max_trees * r.length / total_len), road_tree)
        furn.objects[r.id] = rails + posts + tr
        furn.signals[r.id] = warning_signs(r, ids)
        furn.stats[r.id] = {**stats, **rail_stats}
        if passing is not None:
            furn.passing[r.id], furn.center_marks[r.id] = passing, marks
    for rid, sig in junction_signs(junctions.meta, ids):
        furn.signals[rid].append(sig)
    return furn


@dataclass(frozen=True)
class Stage:
    name: str
    version: int                 # bump when the stage's output changes for the same inputs
    run: Callable
    needs: Tuple[str, ...]       # upstream stages ("terrain" is the input terrain)
    sections: Tuple[str, ...]    # settings sections the stage reads (besides seed); StageConfig enforces this
    cache: bool = True           # False for outputs that are cheaper to recompute than to store


STAGES = (
    Stage("settlements", 1, settlements_stage, ("terrain",), ("settlements",)),
    Stage("network", 2, network_stage, ("terrain", "settlements"), ("network", "roads")),
    Stage("design", 12, design_stage, ("terrain", "network"), ("design",)),
    Stage("junctions", 3, junctions_stage, ("design", "network"), ()),
    Stage("ground", 1, ground_stage, ("terrain", "junctions"), ("design",), cache=False),
    Stage("furniture", 2, furniture_stage, ("ground", "junctions"), ("furniture",)),
)
STAGE = {st.name: st for st in STAGES}


class StageConfig:
    """Read-only view of the settings sections a stage declares (plus seed); reading any other one fails,
    so the stage's cache key cannot miss a setting it uses."""

    def __init__(self, s: Config, stage: Stage):
        self._s, self._stage = s, stage

    def __getattr__(self, k):
        if k == "seed" or k in self._stage.sections:
            return getattr(self._s, k)
        raise AttributeError(f"stage {self._stage.name!r} reads cfg.{k}: add {k!r} to its sections")


def _digest(obj) -> str:
    return hashlib.sha256(json.dumps(obj, sort_keys=True, default=str).encode()).hexdigest()[:16]


def terrain_digest(terrain: Terrain) -> str:
    """Content hash of a terrain (heights, masks and grid), the root of the stage hashes."""
    h = hashlib.sha256(repr((terrain.cell, terrain.h.shape)).encode())
    for arr in (terrain.h, terrain.original, terrain.water, terrain.cover, terrain.flow_area_km2):
        if arr is not None:
            h.update(np.ascontiguousarray(arr).tobytes())
    return h.hexdigest()[:16]


def stage_hashes(s: Config, terrain_key: str) -> Dict[str, str]:
    """Cache key of every stage: its name, version, seed, declared settings sections and its inputs' keys."""
    out = {"terrain": terrain_key}
    for st in STAGES:
        out[st.name] = _digest({"stage": st.name, "version": st.version, "seed": s.seed,
                                "cfg": s.to_dict(st.sections), "needs": [out[n] for n in st.needs]})
    return out


def stage_rng(s: Config, name: str) -> np.random.Generator:
    """Random stream of one stage: changing what one stage draws leaves the others' draws alone."""
    return np.random.default_rng([s.seed, zlib.crc32(name.encode())])


def run_stages(s: Config, terrain: Terrain, cache: str | None = None, targets=None, log=print,
               timings: dict | None = None) -> dict:
    """Run stages 2-7 on `terrain` (or only what `targets` needs) and return {stage name: output}.

    With `cache`, outputs are pickled to <cache>/<stage>/<hash>.pkl and loaded from there when the
    stage's hash (see stage_hashes) is unchanged, so editing a later stage's parameters reruns only it
    and the stages after it. Code changes are not detected: bump the stage's version.
    """
    keys = stage_hashes(s, terrain_digest(terrain))
    out = {"terrain": terrain}
    timings = {} if timings is None else timings

    def get(name):
        if name in out:
            return out[name]
        st = STAGE[name]
        path = os.path.join(cache, name, keys[name] + ".pkl") if cache and st.cache else None
        if path and os.path.exists(path):
            with open(path, "rb") as fh:
                out[name] = pickle.load(fh)
            log(f"  [cached] {name}")
            return out[name]
        inputs = {n: get(n) for n in st.needs}
        t = time.time()
        out[name] = st.run(StageConfig(s, st), stage_rng(s, name), **inputs)
        timings[name] = round(time.time() - t, 2)
        log(f"  [{timings[name]:6.2f}s] {name}")
        if path:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path + ".tmp", "wb") as fh:
                pickle.dump(out[name], fh, protocol=pickle.HIGHEST_PROTOCOL)
            os.replace(path + ".tmp", path)
        return out[name]

    for name in targets or STAGE:
        get(name)
    return out


# ------------------------------------------------------------------------------------- stages 8-11

def validate_stage(xodr: str, ground: Terrain, roads, conn, junctions) -> dict:
    """Stage 9: semantic and furniture checks, plus the road-to-terrain height gap."""
    paved = PavedIndex(roads + conn)
    sem, counts = semantic_check(xodr)
    sem.update(check_guardrails(roads, paved))
    sem.update(check_delineators(roads, paved))
    sem.update(check_crossings(roads, junctions))
    gaps = []
    for r in roads:
        s = r.ref.sample(5.0)
        # exclude structures plus 10 m abutment zones (a real discontinuity, not an error)
        s = s[~r.in_spans(s, [(a - 10.0, b + 10.0) for a, b in r.bridges + r.tunnels])]
        if len(s):
            x, y, _ = r.ref.eval(s)
            gaps.append(np.abs(ground.height(x, y) - r.elev.eval(s)))
    gaps = np.concatenate(gaps) if gaps else np.zeros(1)
    return {"semantic": sem, "counts": counts,
            "terrain_gap_m": {"max": round(float(gaps.max()), 3), "p95": round(float(np.percentile(gaps, 95)), 3)}}


def export_stage(out_dir: str, tag: str, s: Config, ground: Terrain, roads, conn, junctions, net: Network,
                 profiles) -> dict:
    """Stage 10, as [export] says: previews and the Chrono scene; returns {kind: path}."""
    e = s.export
    previews, chrono = e.previews, e.chrono
    files = {}
    if previews:
        total_km = sum(r.length for r in roads) / 1000
        files["plan"] = os.path.join(out_dir, "plan.png")
        render_plan(files["plan"], ground, roads + conn, junctions, net.nodes,
                    f"{tag}: {len(roads)} roads, {len(junctions)} junctions, {total_km:.1f} km")
        longest = max((r for r in roads if r.cls.name == "main"), key=lambda r: r.length, default=roads[0])
        files["profile"] = os.path.join(out_dir, "profile.png")
        render_profile(files["profile"], longest, profiles[longest.id])
    if chrono:
        files["chrono"] = write_chrono(os.path.join(out_dir, "chrono"), tag, ground, roads, conn)
    return files


def build_report(tag: str, s: Config, roads, net: Network, checks: dict) -> dict:
    """Stage 11: counts, per-class totals and per-road stats (timings and files are added by generate)."""
    by_cls = {}
    for r in roads:
        d = by_cls.setdefault(r.cls.name, {"roads": 0, "km": 0.0, "below_r_min": 0, "over_g_max": 0,
                                           "k_violations": 0, "bridges": 0, "tunnels": 0, "climbing_lanes": 0,
                                           "dual_km": 0.0,
                                           "guardrail_km": 0.0})
        d["roads"] += 1
        d["km"] += r.length / 1000
        d["below_r_min"] += int(r.stats["min_radius"] is not None and r.stats["min_radius"] < r.cls.r_min)
        d["over_g_max"] += int(r.stats["max_grade"] > r.cls.g_max + 1e-6)
        d["k_violations"] += r.stats["k_violations"]
        d["bridges"] += len(r.bridges)
        d["tunnels"] += len(r.tunnels)
        d["climbing_lanes"] += len(r.climb["climbing_right"]) + len(r.climb["climbing_left"])
        d["dual_km"] += sum(b - a for a, b in r.climb.get("dual", [])) / 1000
        d["guardrail_km"] += r.stats.get("guardrail_m", 0.0) / 1000
    for d in by_cls.values():
        d["km"] = round(d["km"], 2)
        d["guardrail_km"] = round(d["guardrail_km"], 2)
        d["dual_km"] = round(d["dual_km"], 2)
    sem = checks["semantic"]
    return {
        "tag": tag, "config": s.to_dict(REPORT_KEYS),
        "counts": {**checks["counts"], "trees": sum(o["kind"] == "tree" for r in roads for o in r.objects),
                   "signals": sum(len(r.signals) for r in roads),
                   "guardrails": sum(o["kind"] == "barrier" for r in roads for o in r.objects)},
        "routing": [{"class": a, "method": b, "length_m": round(c)} for a, b, c in net.route_log],
        "by_class": by_cls,
        "semantic": sem,
        "semantic_failures": sum(v["failed"] for v in sem.values()),
        "terrain_gap_m": checks["terrain_gap_m"],
        "roads": [{"id": r.id, "class": r.cls.name, "length": round(r.length, 1), **r.stats,
                   "bridges": [[round(a, 1), round(b, 1)] for a, b in r.bridges],
                   "tunnels": [[round(a, 1), round(b, 1)] for a, b in r.tunnels]} for r in roads],
    }


def generate(s: Config, out_dir: str, log=print, terrain: Terrain | None = None, tag: str | None = None,
             cache: str | None = None) -> dict:
    """Full scene, with the exports [export] asks for. Pass a `terrain` (e.g. from load_terrain) to skip
    stage 1, else [terrain] use is loaded or the terrain synthesized; it is left unchanged (the conformed copy
    is what the exports and the report see). `cache` is a folder for stage outputs shared between scenes
    (see run_stages).

    Terrain and every stage draw from separate random streams, so a saved terrain reproduces the one-shot result.
    `tag` names the scene inside its files (xodr header, report, plots, Chrono); default rural_s<seed>_<generator>.
    """
    os.makedirs(out_dir, exist_ok=True)
    tag = tag or scene_tag(s)
    T0, timings = time.time(), {}

    def tick(name):
        timings[name] = round(time.time() - tick.t, 2)
        tick.t = time.time()
        log(f"  [{timings[name]:6.2f}s] {name}")
    tick.t = time.time()

    t = s.terrain
    if terrain is None and t.use:
        terrain, _ = load_terrain(terrain_path(s.outdir, t.use)); tick("load terrain")
    if terrain is None:
        terrain = generate_terrain(s, np.random.default_rng(terrain_params(s)["seed"])); tick("terrain")
    elif abs(terrain.size - t.size) > 1e-6 or abs(terrain.cell - t.cell) > 1e-6:
        raise ValueError(f"terrain is {terrain.size:g} m / cell {terrain.cell:g} m but the settings say "
                         f"{t.size:g} m / cell {t.cell:g} m")
    info(log, f"terrain {terrain.size:g} m, cell {terrain.cell:g} m; {terrain_info(terrain)}", T0)
    out = run_stages(s, terrain, cache, log=log, timings=timings)
    tick.t = time.time()
    net, design, junc, ground = out["network"], out["design"], out["junctions"], out["ground"]
    roads, conn, junctions = furnish(junc.roads, out["furniture"]), junc.conn, junc.junctions

    xodr = os.path.join(out_dir, "scene.xodr")
    write_xodr(xodr, roads + conn, junctions, s.geo, ground.size, name=tag, crs=ground.crs, origin=ground.origin); tick("write xodr")
    checks = validate_stage(xodr, ground, roads, conn, junctions); tick("validation")
    realism = terrain_realism(terrain); tick("terrain metrics")
    info(log, realism_info(realism_summary(realism)), T0)
    files = {"xodr": xodr, **export_stage(out_dir, tag, s, ground, roads, conn, junctions, net, design.profiles)}
    tick("exports")

    report = build_report(tag, s, roads, net, checks)
    report["terrain_realism"] = {**realism, "summary": realism_summary(realism)}
    files["report"] = os.path.join(out_dir, "report.json")
    with open(files["report"], "w") as fh:
        json.dump(report, fh, indent=1, default=str)
    # timings vary between runs, so they stay out of report.json
    report.update(timings_s=timings, total_s=round(time.time() - T0, 1), files=files)
    return report
