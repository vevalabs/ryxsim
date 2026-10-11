"""Every ryxsim setting in one object, Config: built-in defaults < ryxsim.toml (`--config`) < command-line flags.

Config has a few top-level keys and one frozen dataclass per TOML section ([terrain], [network], ...,
[roads.<class>]). A key has three spellings, all derived from the dataclass fields:
    TOML        [terrain] ruggedness = 0.6          dotted key "terrain.ruggedness" (Config.override)
    flag        --terrain-ruggedness 0.6            (add_flags / from_args)
    name        terrain_ruggedness=0.6              (Config.updated)
Values are checked against the field types and choices wherever they come from. `ryxsim config` prints
dump(Config()) - the template is generated from the fields and their help texts, so it cannot drift.
"""
from __future__ import annotations

import argparse
import dataclasses
import difflib
import functools
import tomllib
import typing
from dataclasses import dataclass, field, fields, replace
from typing import Dict, Optional, Tuple



def setting(default=dataclasses.MISSING, help="", choices=(), example=None, metavar=None, ge=None, gt=None):
    """A settings field: `help` is the TOML comment and flag help; `example` is shown for an unset default;
    a number must be >= `ge` / > `gt`."""
    return field(default=default, metadata={"help": help, "choices": choices, "example": example,
                                            "metavar": metavar, "ge": ge, "gt": gt})


# ------------------------------------------------------------------------------------- road classes

@dataclass(frozen=True)
class RoadClass:
    name: str
    design_speed: float = setting(help="[km/h]")
    g_soft: float = setting(help="grade where the routing cost penalty starts")
    g_max: float = setting(help="hard grade limit")
    r_min: float = setting(help="minimum horizontal radius [m]")
    r_desired: float = setting(help="preferred radius when fitting [m]")
    lane_width: float = setting(help="[m]")
    shoulder_width: float = setting(help="[m]")
    border_width: float = setting(help="[m]")
    k_crest: float = setting(help="minimum K value of crest curves [m per % grade change]")
    k_sag: float = setting(help="minimum K value of sag curves")
    e_max: float = setting(help="maximum superelevation")
    psd: Optional[float] = setting(help="sight distance that marks a passing zone (broken centre line) [m]; "
                                        "unset: no passing logic (no centre line)",
                                   example=300.0)
    pvi_spacing: float = setting(help="spacing of vertical intersection points [m]")
    smooth_sigma: float = setting(help="path smoothing before fitting [m]")
    dp_tolerance: float = setting(help="Douglas-Peucker tolerance [m]")
    max_fit_deviation: float = setting(help="largest deviation allowed when merging PIs [m]")
    route_step: float = setting(help="hybrid A* primitive length [m]")
    route_radius: float = setting(help="tightest primitive radius in the search [m]; the fit enforces r_min")
    radial_approach: float = setting(help="straight approach at junctions [m]")
    center_mark: str = setting(help="centre line", choices=("broken", "none"))
    priority: int = setting(help="higher = more important (junction priority, signs)")
    widening: bool = setting(help="curve widening")
    climbing_lanes: bool = setting(help="climbing lanes on long grades")
    dual_max_slope: Optional[float] = setting(help="two lanes each way on a road whose mean terrain slope "
                                                   "is below this; unset: never",
                                              example=0.08)
    sign_lead: float = setting(help="warning sign distance before a hazard [m]")

    @property
    def half_width(self) -> float:
        return self.lane_width + self.shoulder_width + self.border_width


MAIN = RoadClass(
    name="main", design_speed=80.0, g_soft=0.04, g_max=0.07, r_min=250.0, r_desired=500.0,
    lane_width=3.5, shoulder_width=1.5, border_width=0.5, k_crest=26.0, k_sag=30.0,
    e_max=0.07, psd=250.0, pvi_spacing=160.0, smooth_sigma=22.0, dp_tolerance=6.0,
    max_fit_deviation=14.0, route_step=30.0, route_radius=150.0, radial_approach=45.0, center_mark="broken",
    priority=3, widening=False, climbing_lanes=True, dual_max_slope=0.08, sign_lead=150.0,
)
SECONDARY = RoadClass(
    name="secondary", design_speed=60.0, g_soft=0.05, g_max=0.09, r_min=120.0, r_desired=260.0,
    lane_width=3.25, shoulder_width=1.0, border_width=0.5, k_crest=11.0, k_sag=18.0,
    e_max=0.07, psd=180.0, pvi_spacing=110.0, smooth_sigma=14.0, dp_tolerance=4.0,
    max_fit_deviation=9.0, route_step=24.0, route_radius=90.0, radial_approach=32.0, center_mark="broken",
    priority=2, widening=True, climbing_lanes=False, dual_max_slope=None, sign_lead=100.0,
)
ACCESS = RoadClass(
    name="access", design_speed=40.0, g_soft=0.07, g_max=0.12, r_min=35.0, r_desired=90.0,
    lane_width=2.75, shoulder_width=0.5, border_width=0.3, k_crest=4.0, k_sag=7.0,
    e_max=0.05, psd=None, pvi_spacing=70.0, smooth_sigma=7.0, dp_tolerance=2.5,
    max_fit_deviation=5.0, route_step=16.0, route_radius=32.0, radial_approach=22.0, center_mark="none",
    priority=1, widening=True, climbing_lanes=False, dual_max_slope=None, sign_lead=60.0,
)
CLASSES = {c.name: c for c in (MAIN, SECONDARY, ACCESS)}


# ------------------------------------------------------------------------------------- sections

@dataclass(frozen=True)
class CountrysideConfig:
    """generator "countryside": fBm + ridged noise, carved valleys, rivers and land cover"""
    ruggedness: float = setting(0.5, "0 = rolling farmland, 1 = mountain pass")


@dataclass(frozen=True)
class DemConfig:
    """generator "dem": a window of a real DEM in metres"""
    path: Optional[str] = setting(None, "DEM file: .tif (GeoTIFF), .asc (ESRI ASCII grid), .npy (with input_cell) "
                                  "or a terrain folder", example="tile_utm.tif")
    center: Optional[Tuple[float, float]] = setting(None, "window centre in the DEM's coordinates; default: "
                                                    "middle of the tile", example=(512300.0, 4651200.0),
                                                    metavar=("X", "Y"))
    input_cell: Optional[float] = setting(None, "cell size of the DEM file [m] (needed for .npy, overrides a "
                                          "file header)", example=30.0, gt=0)
    nodata: Optional[float] = setting(None, "nodata value (overrides the file's)", example=-32768.0)


GENERATORS = {"countryside": CountrysideConfig, "dem": DemConfig}   # [terrain.<name>] of each generator
TERRAIN_GENERATORS = tuple(GENERATORS)                                  # modules of ryxsim.terraform.generators


@dataclass(frozen=True)
class TerrainConfig:
    """stage 1: `ryxsim terraform`, and `generate` without terrain.use"""
    generator: str = setting("countryside", "terrain generator; its arguments: [terrain.<name>]",
                             choices=TERRAIN_GENERATORS)
    seed: Optional[int] = setting(None, "terrain seed; default: the top-level seed", example=7, ge=0)
    size: float = setting(3000.0, "tile edge [m] (dem: the window edge)", gt=0)
    cell: float = setting(5.0, "grid resolution [m] (dem: resampled to it)", gt=0)
    use: Optional[str] = setting(None, "build on an existing terrain: a hash under <outdir>/terrains/ or a folder",
                                 example="<terrain hash>")
    countryside: CountrysideConfig = field(default_factory=CountrysideConfig)
    dem: DemConfig = field(default_factory=DemConfig)


assert set(GENERATORS) <= {f.name for f in fields(TerrainConfig)}, "TerrainConfig needs one field per generator"


@dataclass(frozen=True)
class SettlementConfig:
    """stage 2"""
    n_villages: int = setting(3, ge=0)
    n_hamlets: int = setting(5, ge=0)
    n_farms: int = setting(6, ge=0)
    n_entries: int = setting(2, "roads entering the tile from its edge", ge=0)


@dataclass(frozen=True)
class NetworkConfig:
    """stage 3: routing"""
    coarse_cell: float = setting(20.0, "coarse routing grid [m]", gt=0)
    max_route_expansions: int = setting(60000, "hybrid A* search budget per route", gt=0)
    junction_min_spacing: float = setting(160.0, "[m]", ge=0)


@dataclass(frozen=True)
class DesignConfig:
    """stage 4: alignment, profile, structures"""
    junction_radius: float = setting(18.0, "junction centre to the road ends [m]")
    min_approach_angle_deg: float = setting(55.0, "smallest angle between roads meeting at a junction")
    bridge_clearance: float = setting(5.0, "fill higher than this above the ground becomes a bridge [m]")
    tunnel_cut_depth: float = setting(22.0, "cut deeper than this becomes a tunnel [m]")
    tunnel_portal_depth: float = setting(10.0, "a tunnel runs on while the cut stays deeper than this [m]")
    structure_budget: float = setting(0.05, "bridges (except over water and roads) and tunnels: at most this share "
                                            "of the road length; the least needed become fills and cuts", ge=0)


@dataclass(frozen=True)
class FurnitureConfig:
    """stage 7"""
    guardrail_fill_height: float = setting(2.5, "embankment height that gets a guardrail [m]")
    clear_zone: float = setting(6.0, "tree-free zone beside the pavement [m]")
    max_trees: int = setting(1200, "roadside trees in the .xodr", ge=0)


@dataclass(frozen=True)
class GeoConfig:
    """OpenDRIVE road attributes (the georeference comes from a real DEM's CRS; synthetic tiles have none)"""
    country: str = setting("DE")


@dataclass(frozen=True)
class ExportConfig:
    """what the commands write"""
    previews: bool = setting(True, "plan.png, profile.png (terraform: terrain.png)")
    chrono: bool = setting(True, "Chrono OBJ scene for `drive` (terraform: terrain only)")


@dataclass(frozen=True)
class DriveConfig:
    """`ryxsim drive` (needs the optional PyChrono)"""
    vehicle: str = setting("audi-q7", "audi-q7, mini-countryman, fiat-ducato = OpenX Assets vehicles on "
                                       "calibrated models (--vis vsg); json = the Chrono JSON files below",
                           choices=("audi-q7", "mini-countryman", "fiat-ducato", "json"))
    vehicle_file: Optional[str] = setting(None, "--vehicle json: Chrono WheeledVehicle JSON (a path, or relative to "
                                                "Chrono's vehicle data folder)", example="audi/json/audi_Vehicle.json")
    engine_file: Optional[str] = setting(None, "--vehicle json: engine JSON",
                                         example="audi/json/audi_EngineSimpleMap.json")
    transmission_file: Optional[str] = setting(None, "--vehicle json: transmission JSON",
                                               example="audi/json/audi_AutomaticTransmissionSimpleMap.json")
    tire_file: Optional[str] = setting(None, "--vehicle json: tire JSON (all wheels)",
                                       example="audi/json/audi_TMeasyTire.json")
    road: Optional[int] = setting(None, "road to follow; default: the longest main road", example=1)
    speed: float = setting(15.0, "maximum speed [m/s]", gt=0)
    vis: str = setting("vsg", "vsg (Irrlicht if PyChrono has no VSG), irr, or none = headless",
                       choices=("vsg", "irr", "none"))
    terrain_collision: bool = setting(False, "the terrain (not only the road) is solid")
    furniture: bool = setting(True, "load trees, guardrails and posts")


@dataclass(frozen=True)
class Config:
    outdir: str = setting("/tmp/ryxsim", "terrains in <outdir>/terrains/<hash>/, scenes in <outdir>/roads/<hash>/")
    seed: Optional[int] = setting(None, "random seed of every stage; default: a random one (printed)", example=7,
                                  ge=0)
    terrain: TerrainConfig = field(default_factory=TerrainConfig)
    settlements: SettlementConfig = field(default_factory=SettlementConfig)
    network: NetworkConfig = field(default_factory=NetworkConfig)
    design: DesignConfig = field(default_factory=DesignConfig)
    furniture: FurnitureConfig = field(default_factory=FurnitureConfig)
    geo: GeoConfig = field(default_factory=GeoConfig)
    export: ExportConfig = field(default_factory=ExportConfig)
    drive: DriveConfig = field(default_factory=DriveConfig)
    roads: Dict[str, RoadClass] = field(default_factory=lambda: dict(CLASSES))

    def override(self, values: dict, where: str = "") -> "Config":
        """A copy with `values` ({dotted key: value}, e.g. {"terrain.size": 1200.0, "roads.main.g_max": 0.05})
        applied. Unknown keys, wrong types and bad choices raise ConfigError (prefixed with `where`)."""
        tree = {}                          # {name: value or {name: ...}}, the dotted keys as a nested dict
        for key, v in values.items():
            if key not in KEYS:
                raise ConfigError(f"{where}unknown setting {key!r}" + _hint(key, KEYS))
            cls, f = KEYS[key]
            *path, name = key.split(".")
            node = tree
            for p in path:
                node = node.setdefault(p, {})
            node[name] = _coerce(f"{where}{key}", v, _hints(cls)[f.name], f.metadata["choices"],
                                 f.metadata["ge"], f.metadata["gt"])
        return _apply(self, tree)

    def updated(self, **names) -> "Config":
        """override() by flag-style names: updated(seed=3, terrain_size=1200.0, settlements_n_villages=1)."""
        unknown = [k for k in names if k not in NAMES]
        if unknown:
            raise ConfigError(f"unknown setting {unknown[0]!r}" + _hint(unknown[0], NAMES))
        return self.override({NAMES[k]: v for k, v in names.items()})

    def get(self, key: str):
        """Value of a dotted key."""
        obj = self
        for p in key.split("."):
            obj = obj[p] if isinstance(obj, dict) else getattr(obj, p)
        return obj

    def generator_config(self):
        """The [terrain.<name>] section of the selected terrain generator."""
        return getattr(self.terrain, self.terrain.generator)

    def resolved_terrain(self) -> TerrainConfig:
        """The [terrain] section with its seed filled in from the top-level seed."""
        t = self.terrain
        return t if t.seed is not None else replace(t, seed=self.seed)

    def to_dict(self, sections=None) -> dict:
        """{key: value, section: {key: value}, "roads": {class: {key: value}}}, optionally only some
        top-level keys / sections (JSON-ready; a from_dict() of it restores them)."""
        out = {}
        for f in fields(self):
            if sections is not None and f.name not in sections:
                continue
            v = getattr(self, f.name)
            if f.name == "roads":
                out[f.name] = {c: {k: x for k, x in dataclasses.asdict(rc).items() if k != "name"}
                               for c, rc in v.items()}
            else:
                out[f.name] = dataclasses.asdict(v) if dataclasses.is_dataclass(v) else v
        return out

    def from_dict(self, d: dict, where: str = "") -> "Config":
        """override() with a nested {section: {key: value}} dict (a parsed ryxsim.toml or to_dict())."""
        flat = {}

        def walk(node, prefix):
            for k, v in node.items():
                if isinstance(v, dict):
                    walk(v, f"{prefix}{k}.")
                else:
                    flat[prefix + k] = v
        walk(d, "")
        return self.override(flat, where)

    def load(self, path) -> "Config":
        """This, overridden by the keys a ryxsim.toml sets."""
        try:
            with open(path, "rb") as fh:
                raw = tomllib.load(fh)
        except (tomllib.TOMLDecodeError, UnicodeDecodeError) as e:
            raise ConfigError(f"{path}: {e}") from None
        return self.from_dict(raw, f"{path}: ")


class ConfigError(ValueError):
    pass


def _apply(obj, tree):
    """`obj` (a settings dataclass or the roads dict) with the nested updates `tree` applied."""
    if isinstance(obj, dict):
        return {k: _apply(v, tree[k]) if k in tree else v for k, v in obj.items()}
    return replace(obj, **{k: _apply(getattr(obj, k), v) if isinstance(v, dict) else v for k, v in tree.items()})


# ------------------------------------------------------------------------------------- keys

@functools.cache
def _hints(cls):
    return typing.get_type_hints(cls)


def _keys(cls=Config, prefix=""):
    """{dotted key: (owner class, field)} of every setting, in template order (a section's own keys first)."""
    out, nested = {}, {}
    for f in fields(cls):
        tp = _hints(cls)[f.name]
        if cls is Config and f.name == "roads":
            for c in CLASSES:
                nested.update({f"roads.{c}.{rf.name}": (RoadClass, rf) for rf in fields(RoadClass) if rf.name != "name"})
        elif dataclasses.is_dataclass(tp):
            nested.update(_keys(tp, f"{prefix}{f.name}."))
        else:
            out[prefix + f.name] = (cls, f)
    return {**out, **nested}


KEYS = _keys()
NAMES = {k.replace(".", "_"): k for k in KEYS}       # flag-style name -> dotted key
SECTIONS = ["", *dict.fromkeys(k.split(".")[0] for k in KEYS if "." in k)]   # "" = the top-level keys


def section(key: str) -> str:
    """The top-level section of a key ("" for outdir, seed)."""
    return key.split(".")[0] if "." in key else ""


def table(key: str) -> str:
    """The TOML table a key is written in: "terrain.dem" for "terrain.dem.path"."""
    return key.rsplit(".", 1)[0] if "." in key else ""


def _doc(cls) -> str:
    doc = cls.__doc__ or ""
    return "" if doc.startswith(cls.__name__ + "(") else doc         # dataclass's generated signature


def _base(tp):
    """(type without Optional, whether None is allowed)."""
    if typing.get_origin(tp) is typing.Union:
        return next(a for a in typing.get_args(tp) if a is not type(None)), True
    return tp, False


def _coerce(where, value, tp, choices=(), ge=None, gt=None):
    base, optional = _base(tp)
    if value is None:
        if optional:
            return None
        raise ConfigError(f"{where} cannot be unset")
    if typing.get_origin(base) is tuple:
        items = typing.get_args(base)
        if not isinstance(value, (list, tuple)) or len(value) != len(items):
            raise ConfigError(f"{where} must be a list of {len(items)} numbers, got {value!r}")
        return tuple(_coerce(where, v, t) for v, t in zip(value, items))
    if base is float and isinstance(value, int) and not isinstance(value, bool):
        value = float(value)
    if not isinstance(value, base) or (isinstance(value, bool) and base is not bool):
        raise ConfigError(f"{where} must be {base.__name__}, got {value!r}")
    if choices and value not in choices:
        raise ConfigError(f"{where} must be one of {', '.join(choices)}, got {value!r}")
    if ge is not None and value < ge:
        raise ConfigError(f"{where} must be >= {ge}, got {value!r}")
    if gt is not None and value <= gt:
        raise ConfigError(f"{where} must be > {gt}, got {value!r}")
    return value


def _hint(word, options):
    near = difflib.get_close_matches(word, list(options), n=1, cutoff=0.7)
    if not near and "." in word:          # a key that lives in another table: the same name there
        near = [o for o in options if o.rsplit(".", 1)[-1] == word.rsplit(".", 1)[-1]][:1]
    return f"; did you mean {near[0]!r}?" if near else ""


# ------------------------------------------------------------------------------------- command line

def flag(key: str, own: str = "") -> str:
    """--<section>-<key>; a command's `own` section is left out (--size for terrain.size under terraform)."""
    if own and key.startswith(own + "."):
        key = key[len(own) + 1:]
    return "--" + key.replace(".", "-").replace("_", "-")


def add_flags(parser, sections, exclude=(), own=""):
    """One --<section>-<key> flag per setting of `sections` ("" = the top-level keys), grouped by section,
    except the keys equal to or under an `exclude` entry ("terrain.dem" leaves out terrain.dem.*); the flags
    of the `own` section drop its name. Unset flags stay out of the namespace (from_args then keeps the
    file's or the built-in value)."""
    defaults = Config()
    groups = {}
    for key, (cls, f) in KEYS.items():
        if section(key) not in sections or any(key == x or key.startswith(x + ".") for x in exclude):
            continue
        tab = table(key)
        if tab not in groups:
            groups[tab] = parser if not tab else parser.add_argument_group(f"[{tab}] settings", _doc(cls) or None)
        base, _ = _base(_hints(cls)[f.name])
        default = defaults.get(key)
        text = (f.metadata["help"] + (f" (default {default})" if default is not None else "")).replace("%", "%%")
        kw = dict(dest=key.replace(".", "_"), default=argparse.SUPPRESS, help=text.strip())
        if base is bool:
            kw["action"] = argparse.BooleanOptionalAction
        elif typing.get_origin(base) is tuple:
            items = typing.get_args(base)
            kw.update(nargs=len(items), type=items[0], metavar=f.metadata["metavar"])
        elif f.metadata["choices"]:
            kw.update(type=base, choices=f.metadata["choices"])
        else:
            kw.update(type=base, metavar=key.rsplit(".", 1)[-1].upper())
        groups[tab].add_argument(flag(key, own), **kw)


def from_args(settings: Config, namespace) -> Config:
    """`settings` overridden by the setting flags given on the command line."""
    given = {NAMES[k]: v for k, v in vars(namespace).items() if k in NAMES}
    return settings.override(given, "command line: ")


# ------------------------------------------------------------------------------------- TOML

HEADER = """\
# ryxsim settings: `ryxsim --config ryxsim.toml <command>`; `ryxsim config > my.toml` writes this file.
#
# Every key is optional: a command-line flag (--<section>-<key>; none for [roads.<class>]) overrides the file,
# the file overrides the built-in default. Keys that are commented out are unset (TOML has no null).
"""


def _toml_value(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, str):
        return '"' + v.replace("\\", "\\\\").replace('"', '\\"') + '"'
    if isinstance(v, (list, tuple)):
        return "[" + ", ".join(_toml_value(x) for x in v) + "]"
    return repr(float(v)) if isinstance(v, float) else str(v)


def _line(name, value, f):
    text = f"{name} = {_toml_value(value)}" if value is not None else (
        f"# {name} = {_toml_value(f.metadata['example'])}" if f.metadata["example"] is not None else f"# {name}")
    return f"{text:<31} # {f.metadata['help']}" if f.metadata["help"] else text


def dump(settings: Config) -> str:
    """ryxsim.toml text of `settings`, every key with its help as a comment (load() reads it back)."""
    lines, current = [HEADER.rstrip("\n")], None
    for key, (cls, f) in KEYS.items():
        tab = table(key)
        if tab != current:
            current = tab
            doc = _doc(cls)
            lines += ["", f"{'[' + tab + ']':<31} # {doc}" if doc else f"[{tab}]"] if tab else [""]
        lines.append(_line(key.rsplit(".", 1)[-1], settings.get(key), f))
    return "\n".join(lines) + "\n"
