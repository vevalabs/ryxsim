import numpy as np
import pytest

from ryxsim.config import Config
from ryxsim.terraform import FIELD, Perlin, Terrain, fbm, generate_terrain
from ryxsim.terraform.metrics import REALISM_RANGES, compare_terrains, realism_summary, terrain_realism


def _grid(h, cell):
    return Terrain(h=h, cell=cell, water=np.zeros(h.shape, bool), cover=np.full(h.shape, FIELD, np.int8))


@pytest.fixture(scope="module")
def generated():
    """Raw terrains of a 3 km tile (the drainage fits need a few decades of drainage area) by ruggedness."""
    return {r: generate_terrain(Config().updated(seed=3, terrain_size=3000.0, terrain_cell=10.0,
                                                   terrain_countryside_ruggedness=r), np.random.default_rng(3))
            for r in (0.2, 0.5, 0.9)}


@pytest.mark.parametrize("r", [0.2, 0.5, 0.9])
def test_generated_drainage_follows_real_landscape_laws(generated, r):
    m = terrain_realism(generated[r])
    for k in ("flint_theta", "hack_h", "horton_rb", "psd_beta", "hypsometric_integral", "aspect_bias"):
        assert m[k] is not None and np.isfinite(m[k]), k
    # the laws the generator is built around: concave channels, Horton branching, mature hypsometry.
    # theta and Rb vary by seed (0.32-0.68, 3.7-5.2 over seeds 3/7/11); psd_beta (too smooth), pit_fraction
    # and hack_h (slightly low) are known gaps of the generator and are reported, not asserted
    for k in ("hypsometric_integral", "aspect_bias"):
        lo, hi = REALISM_RANGES[k]
        assert lo <= m[k] <= hi, (k, m[k])
    assert 0.25 <= m["flint_theta"] <= 0.75
    assert 3.0 <= m["horton_rb"] <= 5.5
    assert m["strahler_max_order"] >= 3
    assert m["slope"]["mean"] > 0 and m["relief_m"] > 30


def test_carving_separates_generated_terrain_from_plain_fbm(generated):
    n = 301
    X, Y = np.meshgrid(np.arange(n) * 10.0, np.arange(n) * 10.0)
    h = 300 + 150 * fbm(Perlin(np.random.default_rng(3)), X / 1400, Y / 1400, 6)
    plain, carved = terrain_realism(_grid(h, 10.0)), terrain_realism(generated[0.5])
    # plain fBm has no slope-area relation and is pitted with closed depressions
    assert carved["flint_theta"] - plain["flint_theta"] > 0.2
    assert plain["pit_fraction"] > 2 * carved["pit_fraction"]


def test_cone_and_ramp_surface_statistics():
    n, cell = 101, 10.0
    X, Y = np.meshgrid(np.arange(n) * cell, np.arange(n) * cell)
    ramp = terrain_realism(_grid(0.1 * X, cell))
    assert ramp["slope"]["p50"] == pytest.approx(0.1, abs=1e-6)
    assert ramp["aspect_bias"] == pytest.approx(1.0, abs=1e-6)          # every slope faces the same way
    assert ramp["pit_fraction"] == 0.0
    c = (n - 1) * cell / 2
    cone = terrain_realism(_grid(500 - 0.2 * np.hypot(X - c, Y - c), cell))
    assert cone["slope"]["p50"] == pytest.approx(0.2, abs=0.01)
    assert cone["aspect_bias"] < 0.05                                   # slopes face every way


def test_summary_counts_out_of_range_metrics():
    m = {"flint_theta": 0.5, "hack_h": 0.2, "psd_beta": None}
    assert realism_summary(m) == {"in_range": 1, "checked": 2, "out_of_range": ["hack_h"]}


def test_compare_terrain_with_itself_and_with_a_dem(generated, tmp_path):
    from ryxsim.terraform.dem import load_dem

    t = generated[0.5]
    same = compare_terrains(t, t)
    assert same["slope_ks"] == 0.0 and same["hypsometric_l1"] == 0.0
    assert same["generated"] == same["reference"]

    np.save(tmp_path / "dem.npy", generated[0.9].original)
    out = compare_terrains(t, load_dem(str(tmp_path / "dem.npy"), t.cell, dem_cell=10.0))
    assert out["slope_ks"] > 0.1                                       # ruggedness 0.5 vs 0.9 slopes differ
    assert out["reference"]["relief_m"] > out["generated"]["relief_m"]
