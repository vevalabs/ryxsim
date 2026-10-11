# ryxsim

Procedural terrain and road network generator: synthetic or real (DEM) terrain, a routed road network with
designed alignments, profiles and junctions, written as ASAM OpenDRIVE 1.8 plus a Project Chrono scene.

```bash
conda env create -f environment.yml    # includes PyChrono, which is only on conda (projectchrono channel)
conda activate ryxsim
pytest                                 # pytest -m "not slow" skips the full-size tile
```

Without conda, `pip install .` gives everything except `drive`, which needs PyChrono
(`conda install -c projectchrono pychrono=10.0.0`).

Terrain and roads (`--outdir` defaults to `/tmp/ryxsim`):

```bash
ryxsim --seed 7 terraform                                      # synthetic 3 km tile -> <outdir>/terrains/<hash>/
ryxsim terraform --generator dem --dem-path tile_utm.tif --size 2000  # window of a real DEM (in metres)
ryxsim --seed 7 generate --terrain-countryside-ruggedness 0.6  # terrain (or reuse) + roads -> <outdir>/roads/<hash>/
ryxsim --seed 3 generate --terrain-use <terrain hash>          # roads on an existing terrain
ryxsim config > my.toml; ryxsim --config my.toml generate      # every setting in one file (flags still win)
```

Drive a scene in Project Chrono (the `drive` command is only offered when PyChrono is installed):

```bash
ryxsim drive <road hash> --road 2    # Audi Q7 in a VSG window; --vis none for headless, --manual for W/S/A/D
ryxsim drive <road hash> --vehicle mini-countryman   # audi-q7 (default), mini-countryman, fiat-ducato
ryxsim drive <road hash> --vehicle json \
  --vehicle-file audi/json/audi_Vehicle.json --engine-file audi/json/audi_EngineSimpleMap.json \
  --transmission-file audi/json/audi_AutomaticTransmissionSimpleMap.json --tire-file audi/json/audi_TMeasyTire.json
```

`audi-q7`, `mini-countryman` and `fiat-ducato` are glTF models from [OpenX Assets](https://github.com/vevalabs/openx-assets)
(MPL-2.0 AND CC BY 4.0; credits in `src/ryxsim/chrono/vehicles/README.md`). Both drive on vehicle models calibrated
to the makers' data: `audi-q7` on the Q7 3.0 TDI quattro (2,135 kg, 600 N·m, 8-speed, all-wheel drive),
`mini-countryman` on the Countryman Cooper SD ALL4 (1,650 kg, 360 N·m, 8-speed, all-wheel drive),
`fiat-ducato` on the Ducato 30 L1H1 130 MultiJet panel van (1,860 kg, 320 N·m, 6-speed Comfort-Matic, front-wheel
drive). Irrlicht cannot read glTF, so they need `--vis vsg`; `--vis irr` is left for `json` vehicles.

A `json` vehicle is any Chrono `WheeledVehicle` JSON with an engine, a transmission and a tire JSON; a path
that is not a file is looked up in Chrono's vehicle data folder, which is also where the vehicle JSON's own
references are resolved.

A terrain folder holds `elevation.tif`, `landcover.tif`, `realism.json`, `terrain.png` and the Chrono meshes
(`terrain_chrono/`); a road folder holds `scene.xodr` (ASAM OpenDRIVE 1.8), `report.json`, `plan.png`,
`profile.png` and the Chrono scene (`chrono/`). Every setting is a flag
`--<section>-<key>`, without the section in its own command (`terraform --size`, `drive --speed`), except the road classes (`[roads.<class>]`), which only a `--config` file sets;
`ryxsim config` lists them all.

Same seed and settings give byte-identical files. A folder's hash covers every setting that shapes its
content, so an existing folder is reused rather than regenerated; `<outdir>/cache/` keeps the intermediate
stages for the same purpose and can be deleted at any time. A scene on a real DEM carries the DEM's CRS as the
`.xodr` geoReference (with the tile origin as the header offset); a synthetic tile has no georeference.

From Python:

```python
from ryxsim.config import Config
from ryxsim.roads.scene import resolve_scene_dir

s = Config().updated(outdir="/tmp/ryxsim", seed=7, terrain_size=2000.0)   # flag names, `-` -> `_`
chrono_dir = resolve_scene_dir(s)        # <outdir>/roads/<road hash>/chrono, generated if missing
```

## Known limitations

- Road ends can miss their routed end point by a few metres where curve tangents overlap.
- On short roads (two or fewer grade intervals) the grade can exceed the class's `g_max`; `report.json`
  records `max_grade` per road.
- The `dem` generator reads the whole raster into memory and resamples it without low-pass filtering; crop large or
  much finer DEMs first (e.g. `gdalwarp -te ... -tr 5 5 -r average`).
- Depression breaching is slow on large flat areas (lakes, sea, filled nodata).
- Terrain files are not written atomically: delete a terrain folder left by an interrupted run.
- More than 1000 roads in one scene would collide with the connecting-road ids.
