import tomllib
from pathlib import Path

import ryxsim


def test_version_comes_from_pyproject():
    pyproject = tomllib.loads((Path(__file__).parents[1] / "pyproject.toml").read_text())
    assert ryxsim.__version__ == pyproject["project"]["version"]
