"""Vehicle-on-scene simulation core of `ryxsim drive` (needs PyChrono).

A Chrono vehicle (sedan, city bus or HMMWV) starts on the right-lane path of one road of a scene
exported by `ryxsim generate` (its chrono/ folder) and is driven by a Chrono driver's inputs. The road
surface is the collision mesh; with `solid_ground` the terrain (and chassis) is too.
"""
import json
import os

import numpy as np
import pychrono as chrono
import pychrono.vehicle as veh

VEHICLES = ("sedan", "citybus", "hmmwv")


def load_scene(scene_dir):
    with open(os.path.join(scene_dir, "scene.json")) as fh:
        return json.load(fh)


def load_mesh(path):
    return chrono.ChTriangleMeshConnected.CreateFromWavefrontFile(path, True, True)


def add_scenery(sys, scene_dir, scene, furniture=True):
    body = chrono.ChBody()
    body.SetFixed(True)
    for m in scene["meshes"]:
        if not furniture and not m["file"].startswith(("terrain_", "road_")):
            continue
        shape = chrono.ChVisualShapeTriangleMesh()
        shape.SetMesh(load_mesh(os.path.join(scene_dir, m["file"])))
        shape.SetMutable(False)
        shape.SetColor(chrono.ChColor(*m["color"]))
        body.AddVisualShape(shape)
    sys.Add(body)
    return body


class DriveSim:
    STEP = 2e-3     # Chrono integration step [s]

    def __init__(self, scene_dir, vehicle="sedan", road=None, solid_ground=False, furniture=True):
        if vehicle not in VEHICLES:
            raise ValueError(f"vehicle must be one of {VEHICLES}, got {vehicle!r}")
        self.scene_dir, self.scene = scene_dir, load_scene(scene_dir)
        paths = {p["road"]: p for p in self.scene["paths"]}
        if not paths:
            raise ValueError(f"{scene_dir}: the scene has no drivable lane paths (a terrain-only export?)")
        if road is not None and road not in paths:
            raise ValueError(f"no lane path for road {road}; available: {sorted(paths)}")
        self.route = paths[road] if road is not None else self.scene["paths"][0]

        # vehicle at the start of the right-lane path, facing +s
        x0, y0, z0 = self.route["start"]
        car = {"sedan": veh.Sedan, "citybus": veh.CityBus, "hmmwv": veh.HMMWV_Full}[vehicle]()
        car.SetContactMethod(chrono.ChContactMethod_NSC)
        car.SetChassisFixed(False)
        car.SetInitPosition(chrono.ChCoordsysd(chrono.ChVector3d(x0, y0, z0),   # path is 0.5 m above the road
                                               chrono.QuatFromAngleZ(self.route["heading"])))
        if vehicle == "hmmwv":     # sedan and bus have a fixed simple-map engine, automatic gearbox and 2WD
            car.SetEngineType(veh.EngineModelType_SIMPLE_MAP)
            car.SetTransmissionType(veh.TransmissionModelType_AUTOMATIC_SIMPLE_MAP)
            car.SetDriveType(veh.DrivelineTypeWV_AWD)
        car.SetTireType(veh.TireModelType_TMEASY)
        car.SetTireStepSize(1e-3)
        if solid_ground:
            # tires only see the ground *below* their wheel centre, so without a solid chassis a crash
            # into a bank sinks the wheels into the slope and the vehicle drops through the terrain
            car.SetChassisCollisionType(veh.CollisionType_PRIMITIVES)
        car.Initialize()
        car.SetChassisVisualizationType(chrono.VisualizationType_MESH)
        car.SetSuspensionVisualizationType(chrono.VisualizationType_PRIMITIVES)
        car.SetSteeringVisualizationType(chrono.VisualizationType_PRIMITIVES)
        car.SetWheelVisualizationType(chrono.VisualizationType_MESH)
        car.SetTireVisualizationType(chrono.VisualizationType_MESH)
        self.car, self.vehicle, self.system = car, car.GetVehicle(), car.GetSystem()
        self.system.SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)

        # rigid terrain: one collision mesh patch
        mat = chrono.ChContactMaterialNSC()
        mat.SetFriction(0.9)
        mat.SetRestitution(0.01)
        self.terrain = veh.RigidTerrain(self.system)
        solid = self.scene["ground"] if solid_ground else self.scene["collision"]   # road + terrain, or road only
        self.terrain.AddPatch(mat, chrono.CSYSNORM, os.path.join(scene_dir, solid), True, 0.01, False)
        self.terrain.Initialize()
        self.scenery = add_scenery(self.system, scene_dir, self.scene, furniture=furniture)

        self.path = chrono.ChBezierCurve.Read(os.path.join(scene_dir, self.route["file"]), False)
        line = chrono.ChVisualShapeLine()
        line.SetLineGeometry(chrono.ChLineBezier(self.path))
        line.SetNumRenderPoints(max(100, int(self.route["length"] / 2)))
        line.SetColor(chrono.ChColor(1.0, 0.8, 0.0))
        self.scenery.AddVisualShape(line)
        self.pts = np.loadtxt(os.path.join(scene_dir, self.route["file"]), skiprows=1)    # 2 m lane samples

    @property
    def time(self):
        return self.system.GetChTime()

    def step(self, h, inputs, driver=None):
        """One integration step with the driver `inputs`; a Chrono `driver`
        (path follower, interactive) is synchronized and advanced along with the vehicle."""
        t = self.time
        if driver is not None:
            driver.Synchronize(t)
        self.terrain.Synchronize(t)
        self.car.Synchronize(t, inputs, self.terrain)
        if driver is not None:
            driver.Advance(h)
        self.terrain.Advance(h)
        self.car.Advance(h)
