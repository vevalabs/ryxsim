import pytest

pytest.importorskip("pychrono.vehicle")


def test_cli_drives_headless(small_scene, capsys):
    from ryxsim.cli import main

    outdir, road_hash, _ = small_scene
    assert main(["--outdir", outdir, "drive", road_hash, "--vis", "none", "--t-end", "1"]) == 0
    assert "stopped at t=1.0s" in capsys.readouterr().out


AUDI = ("audi/json/audi_Vehicle.json", "audi/json/audi_EngineSimpleMap.json",
        "audi/json/audi_AutomaticTransmissionSimpleMap.json", "audi/json/audi_TMeasyTire.json")


@pytest.mark.parametrize("vehicle", ["bmw", "uaz", "man5t", "man7t", "man10t"])
def test_cli_drives_each_vehicle(small_scene, capsys, vehicle):
    from ryxsim.cli import main

    outdir, road_hash, _ = small_scene
    assert main(["--outdir", outdir, "drive", road_hash, "--vis", "none", "--t-end", "1", "--vehicle", vehicle]) == 0
    assert "stopped at t=1.0s" in capsys.readouterr().out


def test_cli_drives_a_json_vehicle(small_scene, capsys):
    from ryxsim.cli import main

    outdir, road_hash, _ = small_scene
    files = [a for flag, f in zip(("--vehicle-file", "--engine-file", "--transmission-file", "--tire-file"), AUDI)
             for a in (flag, f)]
    assert main(["--outdir", outdir, "drive", road_hash, "--vis", "none", "--t-end", "1", "--vehicle", "json",
                 *files]) == 0
    assert "stopped at t=1.0s" in capsys.readouterr().out


def test_json_vehicle_needs_its_files(small_scene, capsys):
    from ryxsim.cli import main

    outdir, road_hash, _ = small_scene
    assert main(["--outdir", outdir, "drive", road_hash, "--vis", "none", "--vehicle", "json",
                 "--vehicle-file", AUDI[0]]) == 1
    assert "--vehicle json needs" in capsys.readouterr().err



def test_json_vehicle_with_a_solid_chassis(small_scene):
    from ryxsim.chrono.sim import DriveSim, veh

    sim = DriveSim(small_scene[2], "json", solid_ground=True, furniture=False, vehicle_files=AUDI)
    inputs = veh.DriverInputs()
    inputs.m_throttle = 0.3
    while sim.time < 2.0:
        sim.step(sim.STEP, inputs)
    assert sim.vehicle.GetChassisBody().IsCollisionEnabled()
    assert sim.vehicle.GetSpeed() > 1.0
