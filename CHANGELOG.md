# Changelog

## Unreleased

- `drive --vehicle` adds the BMW E90 (`bmw`), the UAZ bus (`uaz`) and the MAN 5t, 7t and 10t trucks
  (`man5t`, `man7t`, `man10t`), and `json`: any Chrono wheeled vehicle given by its vehicle, engine,
  transmission and tire JSON files (`--vehicle-file`, `--engine-file`, `--transmission-file`, `--tire-file`).
- `drive --vehicle audi-q7` and `mini-countryman`: glTF cars from OpenX Assets (VSG only); the wheels spin and
  steer. Both drive on calibrated vehicle models from vehicle-models: the Q7 3.0 TDI quattro and the
  Countryman Cooper SD ALL4. `tools/openx_chrono.py` converts more OpenX
  Assets models.
- `drive --vis` defaults to `vsg` (was `irr`); without PyChrono's VSG module it falls back to Irrlicht.

## 0.1.0

First release.
