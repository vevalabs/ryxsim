# AGENTS.md

Procedural terrain + road generator with a Project Chrono export. Usage is in `README.md`.

## Setup and tests

```bash
conda env create -f environment.yml && conda activate ryxsim
pytest
```

## Layout

- `src/ryxsim/terraform/` — synthetic terrain and DEM import
- `src/ryxsim/roads/` — road network, profiles, junctions, `.xodr` writer
- `src/ryxsim/chrono/` — Chrono meshes, scene and `drive` (needs PyChrono)
- `src/ryxsim/cli.py`, `config.py` — CLI; every setting is a `--<section>-<key>` flag or a TOML key

## Rules

- Same seed + same parameters must give byte-identical output. Don't change generated output in a refactor
  (compare output hashes before and after).
- Python 3.12, 4-space indent; follow `.editorconfig`.
- Keep the core free of PyChrono; only `ryxsim.chrono` may import it.

## Commit conventions

- Use plain imperative subject line (e.g. `Add bounds check for node operands`)
- No Conventional Commits type/scope prefix.
- No branch naming convention.
- Do not add a `Co-Authored-By` trailer to commits in this repo.
