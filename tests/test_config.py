import tomllib

import pytest

import ryxsim.cli as cli
from ryxsim import config as S
from ryxsim.config import CLASSES, Config


def _write(tmp_path, text, name="ryxsim.toml"):
    p = tmp_path / name
    p.write_text(text)
    return str(p)


def _run(monkeypatch, argv):
    """(settings, namespace) the CLI hands to the command of `argv` (its main function is stubbed)."""
    seen = {}
    cmd = next(x for x in argv if x in cli.COMMAND_FLAGS)
    monkeypatch.setattr(cli, "_" + cmd.replace("-", "_"), lambda s, a: seen.update(s=s, a=a))
    cli.main(argv)
    return seen["s"], seen["a"]


def test_template_lists_every_key_and_reads_back_as_the_defaults():
    text = S.dump(Config())
    assert Config().from_dict(tomllib.loads(text)) == Config()
    for key in S.KEYS:                               # set, or commented out when unset (no default)
        name = key.rsplit(".", 1)[-1]
        assert f"\n{name} = " in text or f"\n# {name} = " in text or f"\n# {name}" in text, key
    assert all(Config().roads[c] == rc for c, rc in CLASSES.items())


def test_every_setting_has_a_derived_flag(monkeypatch, capsys):
    with pytest.raises(SystemExit):
        cli.main(["config", "--help"])
    usage = capsys.readouterr().out
    for key in S.KEYS:
        if key.startswith("roads."):                 # road classes: config file only
            assert S.flag(key) not in usage, key
            continue
        assert S.flag(key) + " " in usage or S.flag(key) + "\n" in usage or S.flag(key) + "," in usage, key
    assert S.flag("roads.main.g_max") == "--roads-main-g-max" and S.flag("settlements.n_villages") == "--settlements-n-villages"
    s, _ = _run(monkeypatch, ["config", "--settlements-n-villages", "1", "--no-export-previews",
                              "--terrain-dem-center", "1", "2"])
    assert (s.settlements.n_villages, s.export.previews, s.terrain.dem.center) == (1, False, (1.0, 2.0))


def test_file_overrides_defaults_and_flags_override_the_file(tmp_path, monkeypatch):
    f = _write(tmp_path, 'seed = 11\n[terrain.countryside]\nruggedness = 0.8\n[settlements]\nn_villages = 2\n'
                         '[export]\npreviews = false\nchrono = false\n[roads.main]\ng_max = 0.05\n')
    s, _ = _run(monkeypatch, ["--config", f, "generate"])
    rug = lambda s: s.terrain.countryside.ruggedness                    # noqa: E731
    assert (rug(s), s.settlements.n_villages, s.seed, s.export.previews, s.export.chrono) == (
        0.8, 2, 11, False, False)
    assert s.roads["main"].g_max == 0.05 and s.roads["secondary"] == CLASSES["secondary"]
    s, _ = _run(monkeypatch, ["--config", f, "--seed", "3", "generate", "--export-chrono",
                              "--terrain-countryside-ruggedness", "0.3"])
    assert (rug(s), s.settlements.n_villages, s.seed, s.export.chrono) == (0.3, 2, 3, True)
    s, _ = _run(monkeypatch, ["--config", f, "terraform", "--seed", "4"])  # top-level keys work after the command too
    assert s.seed == 4 and s.terrain.countryside.ruggedness == 0.8
    s, _ = _run(monkeypatch, ["--config", f, "terraform", "--generator", "dem", "--dem-path", "tile.tif",
                              "--dem-input-cell", "10"])
    assert (s.terrain.generator, s.terrain.dem.path, s.terrain.dem.input_cell, s.seed) == ("dem", "tile.tif", 10.0, 11)
    s, _ = _run(monkeypatch, ["terraform"])                                  # no seed: a random one is drawn
    assert isinstance(s.seed, int)


@pytest.mark.parametrize("text, msg", [
    ("[terrain.dem]\nnodata = \"none\"\n", "terrain.dem.nodata must be float"),
    ("[terrain]\nruggedness = 0.5\n", "did you mean 'terrain.countryside.ruggedness'"),
    ("[settlements]\nn_vilages = 2\n", "did you mean 'settlements.n_villages'"),
    ("[setlements]\nn_villages = 2\n", "did you mean 'settlements.n_villages'"),
    ("[roads.mian]\ng_max = 0.1\n", "did you mean 'roads.main.g_max'"),
    ("[roads.main]\ng_max = \"steep\"\n", "g_max must be float"),
    ("[roads.main]\ncenter_mark = \"solid\"\n", "broken, none"),
    ("[terrain.dem]\ncenter = [1, 2, 3]\n", "list of 2"),
    ("[terrain]\nsize = true\n", "size must be float"),
    ("[terrain]\ngenerator = \"desert\"\n", "must be one of countryside"),
    ("seed = 1.5\n", "seed must be int"),
])
def test_bad_settings_are_explained(tmp_path, text, msg):
    with pytest.raises(S.ConfigError, match=msg):
        Config().load(_write(tmp_path, text))


def test_updated_takes_flag_style_names():
    s = Config().updated(terrain_size=1200, settlements_n_villages=1, roads_main_g_max=0.05)
    assert (s.terrain.size, s.settlements.n_villages, s.roads["main"].g_max) == (1200.0, 1, 0.05)
    assert isinstance(s.terrain.size, float)
    with pytest.raises(S.ConfigError, match="did you mean 'settlements_n_villages'"):
        Config().updated(settlements_n_vilages=1)


def test_config_command_prints_the_effective_settings(tmp_path, capsys):
    cli.main(["config"])
    assert capsys.readouterr().out == S.dump(Config())
    f = _write(tmp_path, "[roads.access]\nlane_width = 3.0\n")
    cli.main(["--config", f, "config", "--terrain-size", "1200"])
    eff = Config().load(_write(tmp_path, capsys.readouterr().out, "eff.toml"))
    assert eff.roads["access"].lane_width == 3.0 and eff.terrain.size == 1200.0 and eff.geo == Config().geo


def test_road_class_override_reaches_the_roads_hashes_and_report(tmp_path):
    from ryxsim.roads.pipeline import generate, road_hash, stage_hashes
    from ryxsim.roads.scene import scene_config

    base, steep = Config(), Config().updated(roads_main_g_max=0.05)
    a, b = stage_hashes(base, "t"), stage_hashes(steep, "t")
    assert a["settlements"] == b["settlements"]
    assert all(a[k] != b[k] for k in ("network", "design", "junctions", "furniture"))
    assert road_hash(base, "t") != road_hash(steep, "t")

    opts = Config().updated(outdir=str(tmp_path), seed=3, terrain_size=1200.0, settlements_n_villages=2,
                              settlements_n_hamlets=1, settlements_n_farms=1,
                              export_previews=False, export_chrono=False)
    cfg, terrain, out = scene_config(opts.updated(roads_main_g_max=0.05, furniture_max_trees=50))
    assert out != scene_config(opts)[2]
    rep = generate(cfg, out, log=lambda *x: None, terrain=terrain)
    mains = [r for r in rep["roads"] if r["class"] == "main"]
    assert mains and all(r["max_grade"] <= 0.05 + 1e-6 for r in mains)
    assert rep["config"]["roads"]["main"]["g_max"] == 0.05 and rep["config"]["furniture"]["max_trees"] == 50
    # --from-report reproduces the same settings, hence the same road hash
    again, _, out2 = scene_config(Config().updated(outdir=str(tmp_path)), from_report=rep["files"]["report"])
    assert again.roads == cfg.roads and out2 == out



def test_commands_take_only_their_flags(capsys):
    for argv in (["terraform", "--use", "x"], ["terraform", "--terrain-size", "1"], ["terraform", "--terrain-seed", "1"],
                 ["terraform", "--drive-speed", "1"],
                 ["terraform", "--settlements-n-villages", "1"], ["terraform", "--roads-main-g-max", "1"],
                 ["generate", "--roads-main-g-max", "1"], ["config", "--roads-access-psd", "250"]):
        with pytest.raises(SystemExit):
            cli.main(argv)
    capsys.readouterr()


def test_dem_generator_needs_a_path(tmp_path, capsys):
    f = _write(tmp_path, '[terrain]\ngenerator = "dem"\n')
    assert cli.main(["--config", f, "--outdir", str(tmp_path), "terraform"]) == 1
    assert "terrain.dem.path is not set" in capsys.readouterr().err
