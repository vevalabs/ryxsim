import pytest

pytest.importorskip("pychrono.vehicle")


def test_cli_drives_headless(small_scene, capsys):
    from ryxsim.cli import main

    outdir, road_hash, _ = small_scene
    assert main(["--outdir", outdir, "drive", road_hash, "--vis", "none", "--t-end", "1"]) == 0
    assert "stopped at t=1.0s" in capsys.readouterr().out


AUDI = ("audi/json/audi_Vehicle.json", "audi/json/audi_EngineSimpleMap.json",
        "audi/json/audi_AutomaticTransmissionSimpleMap.json", "audi/json/audi_TMeasyTire.json")


@pytest.mark.parametrize("vehicle", ["audi-q7", "mini-countryman", "fiat-ducato"])
def test_cli_drives_each_vehicle(small_scene, capsys, vehicle):
    from ryxsim.cli import main

    outdir, road_hash, _ = small_scene
    assert main(["--outdir", outdir, "drive", road_hash, "--vis", "none", "--t-end", "1", "--vehicle", vehicle]) == 0
    assert "stopped at t=1.0s" in capsys.readouterr().out


def test_openx_vehicle_credits_its_model(small_scene, capsys):
    from ryxsim.cli import main

    outdir, road_hash, _ = small_scene
    assert main(["--outdir", outdir, "drive", road_hash, "--vis", "none", "--t-end", "0.1",
                 "--vehicle", "audi-q7"]) == 0
    assert "razor24" in capsys.readouterr().out


def test_openx_vehicle_needs_vsg(small_scene):
    from ryxsim.cli import main

    outdir, road_hash, _ = small_scene
    with pytest.raises(SystemExit, match="Irrlicht cannot read"):
        main(["--outdir", outdir, "drive", road_hash, "--vis", "irr", "--vehicle", "mini-countryman"])


def test_openx_wheels_are_on_the_spindles(small_scene):
    from ryxsim.chrono.sim import DriveSim

    sim = DriveSim(small_scene[2], "mini-countryman", furniture=False)
    chassis = sim.vehicle.GetChassisBody().GetFrameRefToAbs()
    for axle in sim.vehicle.GetAxles():
        for wheel in axle.GetWheels():
            spindle = wheel.GetSpindle()
            hub = spindle.GetFrameRefToAbs().TransformPointLocalToParent(
                spindle.GetVisualModel().GetShapeFrame(0).GetPos())
            off = chassis.TransformPointParentToLocal(hub) - chassis.TransformPointParentToLocal(spindle.GetPos())
            assert abs(off.x) < 1e-6 and abs(off.z) < 1e-6 and abs(off.y) < 0.05   # on the axle, at the model's track
    box = sim.body_box
    assert 4.0 < box.max.x - box.min.x < 4.5 and 1.4 < box.max.z - box.min.z < 1.7


def test_audi_q7_is_its_calibrated_model(small_scene):
    from ryxsim.chrono.sim import DriveSim, veh

    data = veh.GetVehicleDataPath()
    sim = DriveSim(small_scene[2], "audi-q7", furniture=False)
    assert abs(sim.vehicle.GetMass() - 2135) < 1                       # Audi's unladen mass, driver included
    assert sim.vehicle.GetDriveline().GetNumDrivenAxles() == 2
    assert veh.GetVehicleDataPath() == data                            # restored for the other vehicles
    DriveSim(small_scene[2], "json", furniture=False, vehicle_files=AUDI)   # names files in Chrono's data


def test_mini_countryman_is_its_calibrated_model(small_scene):
    from ryxsim.chrono.sim import DriveSim

    sim = DriveSim(small_scene[2], "mini-countryman", furniture=False)
    assert abs(sim.vehicle.GetMass() - 1650) < 1                       # BMW's unladen mass, driver included
    assert sim.vehicle.GetDriveline().GetNumDrivenAxles() == 2


def test_fiat_ducato_is_its_calibrated_model(small_scene):
    from ryxsim.chrono.sim import DriveSim

    sim = DriveSim(small_scene[2], "fiat-ducato", furniture=False)
    assert abs(sim.vehicle.GetMass() - 1860) < 1                       # Fiat's unladen mass, driver included
    assert sim.vehicle.GetDriveline().GetNumDrivenAxles() == 1          # front-wheel drive
    box = sim.body_box
    assert 4.9 < box.max.x - box.min.x < 5.1 and 2.2 < box.max.z - box.min.z < 2.3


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
