import pytest

pytest.importorskip("pychrono.vehicle")


def test_cli_drives_headless(small_scene, capsys):
    from ryxsim.cli import main

    outdir, road_hash, _ = small_scene
    assert main(["--outdir", outdir, "drive", road_hash, "--vis", "none", "--t-end", "1"]) == 0
    assert "stopped at t=1.0s" in capsys.readouterr().out
