# OpenX Assets vehicles

`ryxsim drive --vehicle audi-q7`, `mini-countryman` and `fiat-ducato` draw these vehicles (VSG only). Each folder is
made by `tools/openx_chrono.py` from a model of the [OpenX Assets](https://github.com/vevalabs/openx-assets)
release `20250821` (`model3d/<model>/<model>.glb` and `.xoma`):

| Folder | Model | Copyright | License |
|---|---|---|---|
| `audi-q7/` | `m1_audi_q7_2015` | © 2025 Dogan Ulus; © 2019 [razor24](https://sketchfab.com/razor24) | [MPL-2.0](https://mozilla.org/MPL/2.0/) AND [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) |
| `mini-countryman/` | `m1_mini_countryman_2016` | © 2025 Dogan Ulus; © 2019 [razor24](https://sketchfab.com/razor24) | [MPL-2.0](https://mozilla.org/MPL/2.0/) AND [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) |
| `fiat-ducato/` | `n1_fiat_ducato_2014` | © 2025 Dogan Ulus; © 2019 [razor24](https://sketchfab.com/razor24) | [MPL-2.0](https://mozilla.org/MPL/2.0/) AND [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) |

The models were changed: split into the body (`chassis.glb`) and its four wheels (`wheel_<axle>_<side>.glb`,
centred on the hub).

`vehicle.json` describes the car to `drive`: its credits (from the `.xoma`), the body's bounding box, the wheel
centres and the vehicle model that drives it (`model`).

The dynamics:

- `audi-q7`: the calibrated Audi Q7 3.0 TDI quattro model in `m1_audi_q7_2015/`, copied unchanged from the
  vehicle-models project (MPL-2.0; its suspensions, steering and anti-roll bars derive from Project Chrono,
  BSD-3-Clause). Its README lists the sources and the tests against Audi's data.
- `mini-countryman`: the calibrated MINI Cooper SD Countryman ALL4 model in `m1_mini_countryman_2016/`, copied
  unchanged from the vehicle-models project (MPL-2.0; its suspensions, steering and anti-roll bars are the Q7
  model's scaled to its track, so they also derive from Project Chrono, BSD-3-Clause). Its README lists the sources
  and the tests against BMW's data.
- `fiat-ducato`: the calibrated Fiat Ducato 30 L1H1 130 MultiJet Comfort-Matic van model in `n1_fiat_ducato_2014/`,
  copied unchanged from the vehicle-models project (MPL-2.0; its suspensions, steering and anti-roll bar are the
  Q7 model's scaled to its track). Its README lists the sources and the tests against Fiat's data.

Without `--model`, `tools/openx_chrono.py` fits Project Chrono's Audi vehicle and TMeasy tire (BSD-3-Clause) to the
model's wheel centres and wheels instead (`audi_vehicle.json`, `audi_tire.json`).

To rebuild a folder:

```bash
python tools/openx_chrono.py <model>.glb <model>.xoma src/ryxsim/chrono/vehicles/mini-countryman --model m1_mini_countryman_2016
python tools/openx_chrono.py <model>.glb <model>.xoma src/ryxsim/chrono/vehicles/audi-q7 --model m1_audi_q7_2015
python tools/openx_chrono.py <model>.glb <model>.xoma src/ryxsim/chrono/vehicles/fiat-ducato --model n1_fiat_ducato_2014
```
