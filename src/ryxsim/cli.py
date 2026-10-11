"""Command-line interface for ryxsim.

    ryxsim --seed 7 terraform                                      # -> /tmp/ryxsim/terrains/<hash>/elevation.tif, ...
    ryxsim terraform --generator dem --dem-path tile_utm.tif --size 2000   # a 2 km window of a real DEM
    ryxsim --seed 7 generate --terrain-countryside-ruggedness 0.6  # terraform (or reuse), then roads
    ryxsim --seed 3 generate --terrain-use <hash>                  # -> /tmp/ryxsim/roads/<road hash>/scene.xodr, ...
    ryxsim drive <road hash> --road 2                              # drive a scene (only with the optional PyChrono)
    ryxsim config > my.toml; ryxsim --config my.toml generate      # every setting in one file (flags still win)

Every setting (see config.py, or `ryxsim config`) is a flag --<section>-<key> of the commands that use it,
except the road classes ([roads.<class>]), which only a --config file sets.
"""

import argparse
import importlib.util
import json
import os
import random
import sys

from ryxsim import __version__
from ryxsim.errors import SceneError
from ryxsim.config import SECTIONS, Config, ConfigError, add_flags, dump, from_args

SCENE = ("", "terrain", "settlements", "network", "design", "furniture", "geo", "export", "roads")
FILE_ONLY = ("roads",)   # settings without flags: only a --config file sets them
COMMAND_FLAGS = {        # (settings sections whose flags each command takes ("" = outdir, seed), keys left out,
                         #  the command's own section, whose flags drop the section name)
    # terrain.seed is left out: --seed is the top-level seed, which the terrain uses when it has no own seed
    "terraform": (("", "terrain", "export"), ("terrain.use", "terrain.seed"), "terrain"),
    "generate": (SCENE, FILE_ONLY),
    "drive": ((*SCENE, "drive"), FILE_ONLY, "drive"),
    "config": (SECTIONS, FILE_ONLY),
}
SEEDED = ("terraform", "generate", "drive")   # commands that draw a random seed when none is set


def chrono_available() -> bool:
    """Whether the optional PyChrono is installed (found without importing it): `drive` is offered only then."""
    return importlib.util.find_spec("pychrono") is not None


def _terraform(s: Config, args: argparse.Namespace) -> int:
    from ryxsim.terraform.pipeline import terraform_stage

    print(json.dumps(terraform_stage(s, log=lambda *a: print(*a, file=sys.stderr)), indent=1))
    return 0


def _generate(s: Config, args: argparse.Namespace) -> int:
    from ryxsim.roads.pipeline import generate
    from ryxsim.roads.scene import scene_config, stage_cache

    s, terrain, out = scene_config(s, args.from_report)
    rep = generate(s, out, terrain=terrain, tag=os.path.basename(out), cache=stage_cache(s),
                   log=lambda *a: print(*a, file=sys.stderr))
    print(json.dumps({**{k: rep[k] for k in ("tag", "counts", "by_class", "semantic_failures",
                                             "terrain_gap_m", "total_s", "files")},
                      "terrain_realism": rep["terrain_realism"]["summary"]}, indent=1))
    return 0


def _drive(s: Config, args: argparse.Namespace) -> int:
    from ryxsim.chrono.drive import main as drive
    from ryxsim.roads.scene import resolve_scene_dir

    d = resolve_scene_dir(s, scene=args.scene, from_report=args.from_report,
                          log=lambda *a: print(*a, file=sys.stderr))
    plan = os.path.join(os.path.dirname(os.path.normpath(d)), "plan.png")
    print(f"scene {d}")
    print(f"plan  {plan}" if os.path.isfile(plan) else f"plan  (none; `ryxsim generate` renders {plan})")
    args.scene_dir = d
    drive(s, args)
    return 0


def _config(s: Config, args: argparse.Namespace) -> int:
    print(dump(s), end="")
    return 0


def _config_command(func):
    """`func(settings, args)` behind the settings of the parsed `args`: built-in defaults < the --config file
    < the setting flags; a seed is drawn for SEEDED commands that have none."""

    def run(args: argparse.Namespace) -> int:
        try:
            s = Config()
            if args.config:
                s = s.load(args.config)
            s = from_args(s, args)
        except (OSError, ConfigError) as e:
            print(f"ryxsim: {'--config: ' if isinstance(e, OSError) else ''}{e}", file=sys.stderr)
            return 1
        if (args.command in SEEDED and s.seed is None and not getattr(args, "from_report", None)
                and not getattr(args, "scene", None)):
            s = s.updated(seed=random.randrange(1_000_000))
            print(f"seed {s.seed}", file=sys.stderr)
        try:
            return func(s, args)
        except (SceneError, OSError, ValueError) as e:
            print(f"ryxsim: {e}", file=sys.stderr)
            return 1

    return run


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="ryxsim")
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    parser.add_argument("--config", metavar="TOML", help="settings file (see `ryxsim config`); flags override it")
    add_flags(parser, ("",))
    commands = parser.add_subparsers(dest="command", required=True)

    def command(name, func, help, **kw):
        p = commands.add_parser(name, help=help, **kw)
        add_flags(p, *COMMAND_FLAGS[name])
        p.set_defaults(func=_config_command(func))
        return p

    command("terraform", _terraform, "generate a terrain (synthetic, or with --generator dem a window of "
                                     "a real DEM) into <outdir>/terrains/<hash>/")
    generate = command("generate", _generate, "generate an ASAM OpenDRIVE 1.8 scene (+ meshes, previews, "
                                              "Chrono export) into <outdir>/roads/<road hash>/")
    generate.add_argument("--from-report", metavar="JSON", help="rebuild the scene of an existing report.json")
    if chrono_available():
        from ryxsim.chrono import drive

        d = command("drive", _drive, "drive a scene in Project Chrono", description=drive.__doc__,
                    formatter_class=argparse.RawDescriptionHelpFormatter)
        d.add_argument("scene", nargs="?", metavar="ROAD_HASH",
                       help="drive <outdir>/roads/ROAD_HASH/ (or a scene / chrono directory); "
                            "without it the scene is generated (or reused) from the settings")
        d.add_argument("--from-report", metavar="JSON", help="drive the scene of an existing report.json")
        drive.add_arguments(d)
    command("config", _config,
            "print the settings in effect (built-in, --config and flags) as a commented ryxsim.toml")

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
