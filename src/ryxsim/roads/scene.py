"""Scene resolution for `ryxsim generate` / `drive`: settings -> terrain and road-hash folder, generating what is
missing.
The heavy generator modules are imported lazily, so building the CLI parser stays cheap.
"""
import json
import os

from ..errors import SceneError
from ..config import Config


def stage_cache(s: Config):
    """Folder of the cached stage outputs (pipeline.run_stages), shared by every scene under the outdir."""
    return os.path.join(s.outdir, "cache")


def scene_config(s: Config, from_report=None):
    """-> (settings, terrain, <outdir>/roads/<road hash>), running the terraform step unless [terrain] use
    names a terrain. `from_report` (a report.json) replaces the generation settings with that run's, so it
    reproduces the scene. The returned settings describe the terrain actually used."""
    from .pipeline import road_hash
    from ..terraform import load_terrain, terrain_hash
    from ..terraform.pipeline import terraform_stage, terrain_path

    if from_report:
        with open(from_report) as fh:
            try:
                saved = json.load(fh)["config"]
            except (ValueError, TypeError, KeyError):
                raise SceneError(f"{from_report}: not a ryxsim report.json (no config)") from None
        if not isinstance(saved, dict):
            raise SceneError(f"{from_report}: not a ryxsim report.json (no config)")
        s = s.from_dict(saved, f"{from_report}: ")
    if s.terrain.use:
        path = terrain_path(s.outdir, s.terrain.use)
    else:
        # terraform step with the same settings: reuses <outdir>/terrains/<hash>/ if it already exists
        path = terraform_stage(s.updated(export_previews=False, export_chrono=False))["terrain"]
    # the terrain section (generator, its arguments, seed, size, cell) comes from the terrain file
    terrain, meta = load_terrain(path)
    s = s.override({"terrain.use": path, "terrain.size": terrain.size, "terrain.cell": terrain.cell,
                    **_terrain_meta(s, meta)})
    return s, terrain, os.path.join(s.outdir, "roads", road_hash(s, str(meta.get("hash") or terrain_hash(s))))


def _terrain_meta(s: Config, meta: dict) -> dict:
    """{dotted key: value} of the generator settings a terrain file records (generator, seed, and its own
    [terrain.<name>] section, from the {name: {...}} tag)."""
    from ..config import KEYS

    out = {}
    name = meta.get("generator")
    if name is None:
        return out
    out["terrain.generator"] = str(name)
    if "seed" in meta:
        out["terrain.seed"] = int(meta["seed"])
    own = meta.get(name, {})
    prefix = f"terrain.{name}."
    for key in KEYS:
        if key.startswith(prefix):
            k = key[len(prefix):]
            if k in own:
                out[key] = own[k]
    return out


def resolve_scene_dir(s: Config, scene=None, from_report=None, log=print):
    """Chrono folder of `scene` (a road hash under <outdir>/roads/ or a folder), or else of the scene the
    settings describe, generated unless that road hash already has it."""
    from .pipeline import generate

    if scene:
        d = scene if os.path.isdir(scene) else os.path.join(s.outdir, "roads", scene)
        if os.path.isfile(os.path.join(d, "chrono", "scene.json")):
            d = os.path.join(d, "chrono")
        if not os.path.isfile(os.path.join(d, "scene.json")):
            raise SceneError(f"no Chrono scene {scene!r} (looked in {d}); create it with `ryxsim generate`")
        return d
    # same road hash -> same scene, so an existing Chrono export (and plan) is reused
    s, terrain, out = scene_config(s, from_report)
    d = os.path.join(out, "chrono")
    if not (os.path.isfile(os.path.join(d, "scene.json")) and os.path.isfile(os.path.join(out, "plan.png"))):
        generate(s.updated(export_previews=True, export_chrono=True), out,
                 log=log, terrain=terrain, tag=os.path.basename(out), cache=stage_cache(s))
    return d
