import pytest

from ryxsim.cli import main


def test_requires_command():
    with pytest.raises(SystemExit):
        main([])


def test_dem_missing_file(tmp_path, capsys):
    assert main(["terraform", "--generator", "dem", "--dem-path", str(tmp_path / "missing.tif"),
                 "--outdir", str(tmp_path)]) == 1
    assert "missing.tif" in capsys.readouterr().err


@pytest.mark.parametrize("installed", [True, False])
def test_drive_is_offered_only_with_pychrono(monkeypatch, capsys, installed):
    from ryxsim import cli

    monkeypatch.setattr(cli, "chrono_available", lambda: installed)
    with pytest.raises(SystemExit):
        main(["--help"])
    assert ("drive" in capsys.readouterr().out) is installed
    if not installed:
        with pytest.raises(SystemExit):
            main(["drive", "--list"])
        assert "invalid choice: 'drive'" in capsys.readouterr().err


@pytest.mark.parametrize("flags, message", [
    (["--terrain-cell", "0"], "terrain.cell must be > 0"),
    (["--terrain-size", "-100"], "terrain.size must be > 0"),
    (["--settlements-n-villages", "-3"], "settlements.n_villages must be >= 0"),
    (["--seed", "-1"], "seed must be >= 0"),
])
def test_out_of_range_settings_are_one_line_errors(tmp_path, capsys, flags, message):
    assert main(["--outdir", str(tmp_path), "generate", *flags]) == 1
    err = capsys.readouterr().err
    assert message in err and "Traceback" not in err
    assert not any(tmp_path.iterdir())                                 # rejected before anything is written


def test_config_file_that_is_not_utf8(tmp_path, capsys):
    path = tmp_path / "bad.toml"
    path.write_bytes(b"seed = 1 # \xff\xfe\n")
    assert main(["--config", str(path), "config"]) == 1
    assert "bad.toml" in capsys.readouterr().err


def test_report_without_config(tmp_path, capsys):
    path = tmp_path / "report.json"
    path.write_text("{}")
    assert main(["--outdir", str(tmp_path), "generate", "--from-report", str(path)]) == 1
    assert "not a ryxsim report.json" in capsys.readouterr().err
