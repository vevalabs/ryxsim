import json

import numpy as np
import pytest

from ryxsim.roads.pipeline import generate
from ryxsim.config import Config

QUIET = dict(export_previews=False, export_chrono=False)


def cfg_(**kw):
    """Config with `kw` (flag-style names) and no exports unless asked for."""
    return Config().updated(**{**QUIET, **kw})


def test_small_tile_is_consistent(tmp_path):
    cfg = cfg_(seed=3, terrain_size=1800.0, terrain_countryside_ruggedness=0.5, settlements_n_villages=2, settlements_n_hamlets=3,
               settlements_n_farms=3)
    rep = generate(cfg, str(tmp_path), log=lambda *a: None)
    assert rep["semantic_failures"] == 0, rep["semantic"]
    assert rep["counts"]["junctions"] >= 1
    assert rep["terrain_gap_m"]["p95"] < 0.25
    assert rep["terrain_realism"]["summary"]["checked"] >= 5


@pytest.mark.slow
def test_guardrails_stay_off_the_pavement(tmp_path, monkeypatch):
    import ryxsim.roads.pipeline as pl
    from ryxsim.roads.validate import check_guardrails

    cap = {}
    real = pl.check_guardrails

    def grab(roads, paved):
        cap.update(roads=roads, paved=paved)
        return real(roads, paved)
    monkeypatch.setattr(pl, "check_guardrails", grab)
    cfg = cfg_(seed=7, terrain_size=3000.0, terrain_countryside_ruggedness=0.85)
    rep = generate(cfg, str(tmp_path), log=lambda *a: None)
    own, other = rep["semantic"]["guardrail inside own pavement [m]"], rep["semantic"]["guardrail on other roads [m]"]
    assert own["checked"] > 0 and own["failed"] == 0 and other["failed"] == 0
    # delineator posts follow the real road edge (this tile has climbing lanes) and stay off other roads
    posts, cross = rep["semantic"]["delineator inside own pavement [m]"], rep["semantic"]["delineator on other roads"]
    assert posts["checked"] > 0 and posts["failed"] == 0 and cross["failed"] == 0

    # the check catches a rail pushed onto the road
    rail = next(o for r in cap["roads"] for o in r.objects if o["kind"] == "barrier")
    rail["t_knots"] = [(s, 0.5 * t) for s, t in rail["t_knots"]]
    assert check_guardrails(cap["roads"], cap["paved"])["guardrail inside own pavement [m]"]["failed"] == 1


def test_saved_terrain_reproduces_one_shot_scene(tmp_path):
    from ryxsim.terraform.pipeline import terraform_stage

    cfg = cfg_(seed=3, terrain_size=1800.0, terrain_countryside_ruggedness=0.5, settlements_n_villages=2, settlements_n_hamlets=3,
               settlements_n_farms=3)
    files = terraform_stage(cfg.updated(outdir=str(tmp_path / "t")))
    split = generate(cfg.updated(terrain_use=files["terrain"]), str(tmp_path / "a"), log=lambda *a: None)
    whole = generate(cfg, str(tmp_path / "b"), log=lambda *a: None)
    assert json.dumps(split["roads"]) == json.dumps(whole["roads"])   # via json: nan != nan
    assert split["counts"] == whole["counts"]


def test_terraform_is_deterministic_and_hash_addressed(tmp_path):
    import os

    from ryxsim.terraform.pipeline import terraform_stage
    from ryxsim.terraform import load_terrain, terrain_hash

    cfg = cfg_(seed=5, terrain_size=600.0, terrain_countryside_ruggedness=0.4)
    a = terraform_stage(cfg.updated(outdir=str(tmp_path / "a")))
    b = terraform_stage(cfg.updated(outdir=str(tmp_path / "b")))
    assert a["hash"] == b["hash"] == terrain_hash(cfg)
    assert os.path.basename(os.path.dirname(a["terrain"])) == a["hash"]
    with open(a["terrain"], "rb") as fa, open(b["terrain"], "rb") as fb:
        assert fa.read() == fb.read()
    assert load_terrain(a["terrain"])[1]["hash"] == a["hash"]

    # every terrain input changes the hash; road-only settings do not
    for kw in ({"seed": 6}, {"terrain_countryside_ruggedness": 0.41}, {"terrain_size": 650.0},
               {"terrain_cell": 4.0}):
        assert terrain_hash(cfg.updated(**kw)) != a["hash"], kw
    assert terrain_hash(cfg.updated(settlements_n_villages=9, furniture_max_trees=1)) == a["hash"]
    assert terrain_hash(cfg.updated(terrain_dem_center=(1.0, 2.0))) == a["hash"]   # another generator's
    assert load_terrain(a["terrain"])[1]["generator"] == "countryside"


def test_terrain_generators_follow_the_contract(tmp_path):
    from ryxsim.config import TERRAIN_GENERATORS
    from ryxsim.terraform import Terrain, generate_terrain, generator, terrain_params

    np.save(tmp_path / "dem.npy", np.add.outer(np.arange(40.0), np.arange(40.0)))      # a 390 m tilted plane
    args = {"dem": dict(terrain_dem_path=str(tmp_path / "dem.npy"), terrain_dem_input_cell=10.0)}
    assert set(args) <= set(TERRAIN_GENERATORS)
    for name in TERRAIN_GENERATORS:
        cfg = cfg_(seed=2, terrain_size=300.0, terrain_cell=10.0, terrain_generator=name, **args.get(name, {}))
        gen = generator(name)
        assert isinstance(gen.VERSION, int) and terrain_params(cfg)["generator"] == name
        t = generate_terrain(cfg, np.random.default_rng(2))
        assert isinstance(t, Terrain) and t.shape == (31, 31) and t.cell == 10.0, name
    with pytest.raises(ValueError, match="must be one of countryside"):
        cfg_(terrain_generator="desert")
    with pytest.raises(ValueError, match="unknown terrain generator"):
        generator("desert")


def test_terraform_keeps_existing_files(tmp_path, monkeypatch):
    import os

    import ryxsim.terraform.pipeline as pl

    cfg = cfg_(seed=5, terrain_size=600.0, terrain_countryside_ruggedness=0.4)
    cfg = cfg.updated(outdir=str(tmp_path), export_previews=True)
    first = pl.terraform_stage(cfg)
    mtimes = {k: os.path.getmtime(first[k]) for k in ("terrain", "plan")}

    def boom(*a, **k):
        raise AssertionError("existing terrain was regenerated")
    for name in ("generate_terrain", "save_terrain", "load_terrain"):
        monkeypatch.setattr(pl, name, boom)
    monkeypatch.setattr("ryxsim.preview.render_terrain", boom)      # imported when a preview is drawn
    again = pl.terraform_stage(cfg)
    assert again == first
    assert {k: os.path.getmtime(again[k]) for k in mtimes} == mtimes


def test_road_hash_covers_terrain_and_road_parameters():
    from ryxsim.roads.pipeline import road_hash

    cfg = cfg_(seed=5, terrain_size=600.0, terrain_countryside_ruggedness=0.4)
    h = road_hash(cfg, "a" * 16)
    assert h == road_hash(cfg, "a" * 16) and len(h) == 16
    assert road_hash(cfg, "b" * 16) != h
    for kw in ({"seed": 6}, {"settlements_n_villages": 9}, {"furniture_max_trees": 1}, {"geo_country": "AT"},
               {"roads_main_g_max": 0.05}):
        assert road_hash(cfg.updated(**kw), "a" * 16) != h, kw
    # terrain settings only enter through the terrain hash, the file path never does; nor do exports
    for kw in ({"terrain_size": 650.0}, {"terrain_cell": 4.0}, {"terrain_countryside_ruggedness": 0.41},
               {"terrain_use": "/x/elevation.tif"}, {"export_previews": False}):
        assert road_hash(cfg.updated(**kw), "a" * 16) == h, kw


def test_generate_leaves_the_given_terrain_unchanged(tmp_path):
    import numpy as np

    from ryxsim.terraform import generate_terrain, terrain_params

    cfg = cfg_(seed=3, terrain_size=1200.0, terrain_countryside_ruggedness=0.5, settlements_n_villages=1, settlements_n_hamlets=2,
               settlements_n_farms=2)
    terrain = generate_terrain(cfg, np.random.default_rng(terrain_params(cfg)["seed"]))
    h = terrain.h.copy()
    generate(cfg, str(tmp_path), log=lambda *a: None, terrain=terrain)
    assert np.array_equal(terrain.h, h)


def test_stage_hashes_change_only_downstream():
    from ryxsim.roads.pipeline import STAGES, stage_hashes

    cfg = cfg_(seed=5, terrain_size=600.0, terrain_countryside_ruggedness=0.4)
    base = stage_hashes(cfg, "t" * 16)
    names = [st.name for st in STAGES]

    def changed(**kw):
        h = stage_hashes(cfg.updated(**kw), "t" * 16)
        return [n for n in names if h[n] != base[n]]
    assert changed(furniture_max_trees=1) == ["furniture"]
    assert changed(design_tunnel_cut_depth=30.0) == ["design", "junctions", "ground", "furniture"]
    assert changed(network_coarse_cell=25.0) == names[1:]
    assert changed(roads_access_lane_width=3.0) == names[1:]
    assert changed(seed=6) == names
    assert changed(geo_country="AT", export_previews=False) == []   # writer / export settings: road hash only
    assert stage_hashes(cfg, "u" * 16)["settlements"] != base["settlements"]


def test_stage_reading_an_undeclared_field_fails():
    import pytest

    from ryxsim.roads.pipeline import STAGE, StageConfig

    view = StageConfig(Config().updated(seed=7), STAGE["furniture"])
    assert view.furniture.max_trees == 1200 and view.seed == 7
    with pytest.raises(AttributeError, match="sections"):
        view.network


def test_cached_stages_reproduce_the_scene(tmp_path):
    cfg = cfg_(seed=3, terrain_size=1200.0, terrain_countryside_ruggedness=0.5, settlements_n_villages=1, settlements_n_hamlets=2,
               settlements_n_farms=2)
    cache = str(tmp_path / "cache")

    def run(c, name):
        lines = []
        rep = generate(c, str(tmp_path / name), log=lines.append, cache=cache)
        with open(rep["files"]["xodr"]) as fh:
            xodr = fh.readlines()
        return rep, xodr, {ln.split("]")[1].strip() for ln in lines if ln.startswith("  [cached]")}

    first, xodr, cached = run(cfg, "a")
    assert cached == set()
    again, xodr2, cached = run(cfg, "b")
    assert cached == {"settlements", "network", "design", "junctions", "furniture"}
    assert xodr2 == xodr and json.dumps(again["roads"]) == json.dumps(first["roads"])
    assert "network" not in again["timings_s"]

    fewer, _, cached = run(cfg.updated(furniture_max_trees=10), "c")
    assert cached == {"settlements", "network", "design", "junctions"}
    assert fewer["counts"]["trees"] <= 10 < first["counts"]["trees"]


def test_same_settings_give_byte_identical_files(tmp_path):
    import hashlib
    import os

    cfg = cfg_(seed=5, terrain_size=1200.0, settlements_n_villages=2, settlements_n_hamlets=1, settlements_n_farms=1,
               export_chrono=True)

    def digests(name):
        out = tmp_path / name
        generate(cfg, str(out), log=lambda *a: None)
        return {os.path.relpath(os.path.join(d, f), out): hashlib.sha256(open(os.path.join(d, f), "rb").read()).digest()
                for d, _, fs in os.walk(out) for f in fs}

    first = digests("a")
    assert {"scene.xodr", "report.json"} <= set(first)
    assert digests("b") == first
    xodr = (tmp_path / "a" / "scene.xodr").read_text()
    assert "date=" not in xodr and "<geoReference" not in xodr           # synthetic tile: no georeference


def test_too_few_villages_is_a_clear_error(tmp_path):
    with pytest.raises(ValueError, match="at least 2 villages"):
        generate(cfg_(seed=3, terrain_size=600.0, settlements_n_villages=1, settlements_n_entries=0,
                      settlements_n_hamlets=0, settlements_n_farms=0), str(tmp_path), log=lambda *a: None)
