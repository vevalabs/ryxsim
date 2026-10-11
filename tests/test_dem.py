import json
import os

import numpy as np
import pytest

from ryxsim.config import Config
from ryxsim.terraform.dem import load_dem
from ryxsim.terraform import FOREST, generate_terrain, hydrology, load_terrain, save_terrain


def _write_asc(path, h, cell, x0=0.0, y0=0.0, nodata=-9999.0):
    """`h` with row 0 = south, written north row first as in the file format."""
    with open(path, "w") as fh:
        fh.write(f"ncols {h.shape[1]}\nnrows {h.shape[0]}\nxllcorner {x0}\nyllcorner {y0}\ncellsize {cell}\n"
                 f"NODATA_value {nodata}\n")
        np.savetxt(fh, h[::-1], fmt="%.3f")


def test_asc_window_is_cropped_resampled_and_georeferenced(tmp_path):
    rows, cols, cell, x0, y0 = 40, 60, 30.0, 500000.0, 4600000.0
    i, j = np.mgrid[:rows, :cols]
    h = 100.0 + 2.0 * i + 1.0 * j                         # linear: resampling must reproduce it exactly
    h[20, 30] = -9999.0
    path = str(tmp_path / "dem.asc")
    _write_asc(path, h, cell, x0, y0)

    # pixel centres are at x0 + (j + 0.5) cell; take a 600 m window around pixel (20, 30)
    cx, cy = x0 + 30.5 * cell, y0 + 20.5 * cell
    t = load_dem(path, cell=10.0, size=600.0, center=(cx, cy))
    assert t.h.shape == (61, 61) and t.cell == 10.0
    assert t.h[30, 30] == pytest.approx(100 + 2 * 20 + 30, abs=2.0)   # nodata at the centre: a neighbour's value
    assert t.h[0, 0] == pytest.approx(100 + 2 * 10 + 20, abs=1e-6)    # south-west corner: 300 m off = 10 pixels
    assert t.h[-1, 0] > t.h[0, 0]                                     # row index grows northwards
    assert np.allclose(np.diff(t.h[5]), 10.0 / cell, atol=1e-9)       # 1 m per 30 m pixel, sampled every 10 m

    with pytest.raises(ValueError, match="leaves the tile"):
        load_dem(path, cell=10.0, size=600.0, center=(x0 + 100.0, cy))
    whole = load_dem(path, cell=30.0)                                 # default: largest centred square
    assert whole.h.shape == (rows, rows)
    with pytest.raises(ValueError, match="degrees"):
        load_dem(path, cell=10.0, dem_cell=0.0003)


def test_npy_needs_cell_size(tmp_path):
    np.save(tmp_path / "dem.npy", np.zeros((8, 8)))
    with pytest.raises(ValueError, match="cell size"):
        load_dem(str(tmp_path / "dem.npy"), cell=10.0)
    assert load_dem(str(tmp_path / "dem.npy"), cell=10.0, dem_cell=10.0).h.shape == (8, 8)


def test_geotiff_window(tmp_path):
    import rasterio
    from rasterio.transform import from_origin

    rows, cols, cell = 30, 40, 20.0
    i, j = np.mgrid[:rows, :cols]
    h = (100.0 + 3.0 * i + j).astype(np.float32)                    # row 0 = south
    h[0, 0] = -32768
    path = str(tmp_path / "dem.tif")
    with rasterio.open(path, "w", driver="GTiff", width=cols, height=rows, count=1, dtype="float32",
                       crs="EPSG:32633", transform=from_origin(300000, 5000000, cell, cell), nodata=-32768) as dst:
        dst.write(h[::-1], 1)                                        # GeoTIFF rows run north to south
    t = load_dem(path, cell=20.0)
    assert t.h.shape == (rows, rows)
    assert t.h.min() > 0                                             # nodata filled
    assert t.h[-1, 0] > t.h[0, 0]
    with rasterio.open(str(tmp_path / "geo.tif"), "w", driver="GTiff", width=4, height=4, count=1, dtype="float32",
                       crs="EPSG:4326", transform=from_origin(10, 45, 0.0003, 0.0003)) as dst:
        dst.write(np.zeros((4, 4), np.float32), 1)
    with pytest.raises(ValueError, match="geographic"):
        load_dem(str(tmp_path / "geo.tif"), cell=10.0)



def test_terrain_geotiffs_round_trip_exactly(tmp_path):
    import rasterio

    t = generate_terrain(Config().updated(seed=2, terrain_size=300.0, terrain_cell=10.0), np.random.default_rng(2))
    save_terrain(tmp_path, t, hash="abc", seed=2, ruggedness=0.5)
    back, meta = load_terrain(str(tmp_path))
    for k in ("original", "water", "cover", "flow_area_km2"):
        assert np.array_equal(getattr(back, k), getattr(t, k)), k
    assert back.cell == t.cell and back.origin == (0.0, 0.0) and back.crs is None
    assert meta == {"hash": "abc", "seed": 2, "ruggedness": 0.5}
    assert load_terrain(str(tmp_path / "elevation.tif"))[1] == meta
    with rasterio.open(tmp_path / "elevation.tif") as src:                # what a GIS sees: node (0, 0) south-west
        assert src.tags()["AREA_OR_POINT"] == "Point" and src.descriptions == ("ground", "flow_area_km2")
        assert src.xy(src.height - 1, 0) == (0.0, 0.0)
        assert src.read(1)[-1, 0] == t.original[0, 0]


def test_imported_patch_keeps_the_dem_georeference(tmp_path):
    import rasterio
    from rasterio.transform import from_origin

    rows, cols, cell = 30, 40, 20.0
    path = str(tmp_path / "dem.tif")
    with rasterio.open(path, "w", driver="GTiff", width=cols, height=rows, count=1, dtype="float32",
                       crs="EPSG:32633", transform=from_origin(300000, 5000000, cell, cell)) as dst:
        dst.write(np.full((rows, rows), 100.0, np.float32)[:, :1].repeat(cols, 1), 1)
    t = load_dem(path, cell=10.0, size=200.0, center=(300400.0, 4999600.0))
    assert t.origin == (300300.0, 4999500.0) and "32633" in t.crs
    save_terrain(tmp_path / "t", t)
    back, _ = load_terrain(str(tmp_path / "t"))
    assert back.origin == t.origin and rasterio.crs.CRS.from_wkt(back.crs).to_epsg() == 32633
    assert load_dem(str(tmp_path / "t"), cell=10.0).h.shape == t.h.shape    # a terrain folder is a DEM too

def test_hydrology_derives_rivers_and_cover_without_touching_heights():
    t = generate_terrain(Config().updated(seed=4, terrain_size=1500.0, terrain_cell=10.0, terrain_countryside_ruggedness=0.6),
                         np.random.default_rng(4))
    h = t.h.copy()
    d = hydrology(h, 10.0, np.random.default_rng(1))
    assert np.array_equal(d.h, h)
    assert d.water.any() and (d.cover == FOREST).any()
    assert d.flow_area_km2[d.water].min() >= 0.35 * 0.99                # rivers drain at least 0.35 km2
    # rivers follow the generator's own valleys
    assert (d.water & t.water).sum() > 0.3 * d.water.sum()


@pytest.fixture(scope="module")
def imported(tmp_path_factory):
    """A generated 1.5 km terrain exported as a bare .npy 'DEM' and imported back with the dem generator."""
    from ryxsim.cli import main
    import contextlib, io

    tmp = tmp_path_factory.mktemp("dem")
    t = generate_terrain(Config().updated(seed=3, terrain_size=1500.0, terrain_cell=10.0, terrain_countryside_ruggedness=0.6),
                         np.random.default_rng(3))
    np.save(tmp / "dem.npy", t.original)
    out = str(tmp / "out")
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        assert main(["--outdir", out, "--seed", "0", "terraform", "--generator", "dem",
                     "--dem-path", str(tmp / "dem.npy"), "--no-export-chrono",
                     "--dem-input-cell", "10", "--size", "1200", "--cell", "10"]) == 0
    return out, json.loads(buf.getvalue())


def test_dem_import_writes_a_reusable_terrain_folder(imported, monkeypatch):
    import ryxsim.terraform.pipeline as pl

    out, files = imported
    assert files["terrain"] == os.path.join(out, "terrains", files["hash"], "elevation.tif")
    t, meta = load_terrain(files["terrain"])
    assert t.h.shape == (121, 121) and t.cell == 10.0
    assert t.water.any() and meta["hash"] == files["hash"] and meta["seed"] == 0
    assert os.path.isfile(files["plan"]) and os.path.isfile(files["realism"])

    def boom(*a, **k):
        raise AssertionError("existing terrain was rebuilt")
    for name in ("save_terrain", "load_terrain"):
        monkeypatch.setattr(pl, name, boom)
    monkeypatch.setattr("ryxsim.preview.render_terrain", boom)      # imported when a preview is drawn
    assert meta["generator"] == "dem" and meta["dem"]["input_cell"] == 10.0
    s = Config().updated(outdir=out, terrain_generator="dem", terrain_dem_path=meta["dem"]["path"],
                           terrain_dem_input_cell=10.0, terrain_size=1200.0, terrain_cell=10.0,
                           terrain_seed=0, export_chrono=False)
    again = pl.terraform_stage(s)
    assert again == files
    monkeypatch.undo()
    assert pl.terraform_stage(s.updated(terrain_seed=1, export_previews=False))["hash"] != files["hash"]


def test_dem_import_reports_a_bad_file(tmp_path, capsys):
    from ryxsim.cli import main

    np.save(tmp_path / "dem.npy", np.zeros((8, 8)))
    assert main(["--outdir", str(tmp_path), "terraform", "--generator", "dem",
                 "--dem-path", str(tmp_path / "dem.npy")]) == 1
    assert "cell size" in capsys.readouterr().err


def test_roads_on_an_imported_terrain(imported):
    from ryxsim.roads.pipeline import generate
    from ryxsim.roads.scene import scene_config

    out, files = imported
    cfg, terrain, scene = scene_config(Config().updated(outdir=out, seed=3, terrain_use=files["hash"],
                                                          settlements_n_villages=1, settlements_n_hamlets=2,
                                                          settlements_n_farms=2))
    assert terrain.size == 1200.0 and cfg.terrain.size == 1200.0
    rep = generate(cfg.updated(export_previews=False, export_chrono=False),
                   scene, log=lambda *a: None, terrain=terrain)
    assert rep["semantic_failures"] == 0, rep["semantic"]
    assert rep["counts"]["roads"] >= 1
    assert rep["terrain_realism"]["summary"]["checked"] >= 5


def test_dem_in_feet_is_rejected(tmp_path):
    import rasterio
    from rasterio.transform import from_origin

    path = str(tmp_path / "feet.tif")
    with rasterio.open(path, "w", driver="GTiff", width=4, height=4, count=1, dtype="float32",
                       crs="EPSG:2263", transform=from_origin(980000, 200000, 30, 30)) as dst:
        dst.write(np.zeros((4, 4), np.float32), 1)
    with pytest.raises(ValueError, match="not metres"):
        load_dem(path, cell=10.0)


@pytest.mark.parametrize("text, message", [
    ("", "header lacks ncols, nrows, cellsize"),
    ("ncols 2\nnrows 2\nxllcorner 0\nyllcorner 0\ndx 10\ndy 10\n1 2\n3 4\n", "header lacks cellsize"),
    ("ncols 2\nnrows 2\ncellsize\n1 2\n3 4\n", "bad ESRI ASCII grid header"),
])
def test_malformed_asc(tmp_path, text, message):
    path = tmp_path / "bad.asc"
    path.write_text(text)
    with pytest.raises(ValueError, match=message):
        load_dem(str(path), cell=10.0)


def test_unknown_landcover_values_are_rejected(tmp_path):
    t = generate_terrain(Config().updated(terrain_size=200.0, terrain_cell=10.0), np.random.default_rng(1))
    t.cover[0, 0] = 7
    save_terrain(str(tmp_path), t)
    with pytest.raises(ValueError, match=r"found \[7\]"):
        load_terrain(str(tmp_path))
