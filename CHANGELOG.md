# Changelog

## 0.2.0

- `drive --vehicle json`: any Chrono wheeled vehicle given by its vehicle, engine, transmission and tire JSON
  files (`--vehicle-file`, `--engine-file`, `--transmission-file`, `--tire-file`).
- `drive --vehicle audi-q7`, `mini-countryman` and `fiat-ducato`: glTF vehicles from OpenX Assets (VSG only); the
  wheels spin and steer. All drive on calibrated vehicle models from vehicle-models: the Q7 3.0 TDI quattro, the
  Countryman Cooper SD ALL4 and the Ducato 30 L1H1 130 MultiJet van. `tools/openx_chrono.py` converts more OpenX Assets models.
- `drive` no longer offers Chrono's built-in vehicles (`sedan`, `citybus`, `hmmwv`); `--vehicle` defaults to
  `audi-q7`.
- `drive --vis` defaults to `vsg` (was `irr`); without PyChrono's VSG module it falls back to Irrlicht.

## 0.1.0

First release.
