import os

import pytest


@pytest.fixture(scope="session")
def small_scene(tmp_path_factory):
    """(outdir, road hash, chrono folder) of a small generated scene with its Chrono export."""
    from ryxsim.config import Config
    from ryxsim.roads.scene import resolve_scene_dir

    outdir = str(tmp_path_factory.mktemp("ryxsim"))
    d = resolve_scene_dir(Config().updated(outdir=outdir, seed=3, terrain_size=1200.0, settlements_n_villages=1,
                                           settlements_n_hamlets=2, settlements_n_farms=2), log=lambda *a: None)
    return outdir, os.path.basename(os.path.dirname(d)), d
