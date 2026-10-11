"""ryxsim simulation package."""

from importlib.metadata import PackageNotFoundError, version
from pathlib import Path
import tomllib

try:
    __version__ = version("ryxsim")
except PackageNotFoundError:
    pyproject_path = Path(__file__).resolve().parents[2] / "pyproject.toml"
    if pyproject_path.exists():
        with pyproject_path.open("rb") as pyproject_file:
            __version__ = tomllib.load(pyproject_file)["project"]["version"]
    else:
        __version__ = "0.0.0"
