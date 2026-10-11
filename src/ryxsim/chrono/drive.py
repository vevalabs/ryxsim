"""Drive a vehicle (a sedan, city bus, HMMWV, BMW E90, UAZ bus, MAN truck or a Chrono JSON vehicle) through a
generated scene in Project Chrono.

Chrono has no OpenDRIVE reader, so the scene is driven from its OBJ meshes + lane paths
(the chrono/ folder `ryxsim generate` writes). Give a road hash, or the scene options of
`ryxsim generate` to build (or reuse) the scene first. Needs PyChrono:

    ryxsim drive <road hash> [--vis irr] [--road 2]
    ryxsim --seed 7 drive --terrain-countryside-ruggedness 0.85

The road surface is the collision mesh; terrain, markings and furniture are visual only
(add --terrain-collision to make the terrain solid as well). --list prints the available paths.

--manual drives with the keyboard instead of the path follower (the terrain and chassis are then
solid too, so leaving the road or hitting a bank behaves like a crash rather than a fall-through):
    W / S   accelerate / decelerate (throttle and brake on one axis)
    A / D   steer left / right            C  centre steering      R  release pedals
    T       toggle manumatic gearbox      ] / [  shift up / down (manumatic)
    1-4     camera chase / follow / track / inside      arrow keys  camera angle and distance
(VSG lists these under "Vehicle controls help".) The run lasts until the window is closed.
"""
import math

import numpy as np

# .sim (PyChrono) is imported in the functions that need it: the CLI builds its parser from this module


def speed_profile(pts, v_max, a_lat=3.0, a_dec=3.0):
    """Curvature-limited speed along the path with a braking-distance backward pass."""
    d = np.diff(pts[:, :2], axis=0)
    ds = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)
    h = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    k = np.abs(np.gradient(h, np.cumsum(ds)))
    k = np.convolve(k, np.ones(3) / 3, mode="same")
    v = np.minimum(v_max, np.sqrt(a_lat / np.maximum(k, 1e-9)))
    v = np.append(v, v[-1])
    for i in range(len(v) - 2, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * a_dec * ds[i]))
    return np.maximum(v, 3.0)


def chase_camera(bb):
    """Chase camera sized to the body box `bb` (chassis frame, x forward): aim above the body centre, stay ~2 body
    heights behind the rear."""
    from .sim import chrono

    length, height = bb.max.x - bb.min.x, bb.max.z - bb.min.z
    target = chrono.ChVector3d(0.5 * (bb.min.x + bb.max.x), 0, bb.max.z + 0.2)
    return target, 0.5 * length + 2.0 * height, 0.6 * height


def add_arguments(ap):
    """The run options that are not settings (vehicle, road, speed, ... are: [drive] / --<key>)."""
    ap.add_argument("--manual", action="store_true", help="drive with the keyboard (W/S/A/D)")
    ap.add_argument("--t-end", type=float, default=None, help="stop after this many seconds")
    ap.add_argument("--list", action="store_true", help="list the available road paths and exit")


def main(s, a):
    """Drive the Chrono scene in `a.scene_dir` with the [drive] settings of `s` and the options of add_arguments()."""
    from .sim import OPENX, DriveSim, chrono, load_scene, veh

    dr = s.drive
    if a.manual and dr.vis == "none":
        raise SystemExit("--manual needs a window (--vis irr or vsg)")
    if a.t_end is None:
        a.t_end = math.inf if a.manual else 600.0

    backend = dr.vis
    if backend == "vsg":
        try:
            import pychrono.vsg3d  # noqa: F401  (registers the VSG backend)
        except ImportError:
            print("PyChrono has no VSG module; falling back to Irrlicht (--vis irr)")
            backend = "irr"
    if backend == "irr" and dr.vehicle in OPENX:
        raise SystemExit(f"--vehicle {dr.vehicle} is drawn from glTF files, which Irrlicht cannot read; "
                         "use --vis vsg (or none)")

    scene = load_scene(a.scene_dir)
    if a.list:
        for p in scene["paths"]:
            print(f"road {p['road']:4d}  {p['class']:10s} {p['length']:8.1f} m")
        return
    # off-road the terrain is solid; the chassis then collides with it too
    sim = DriveSim(a.scene_dir, dr.vehicle, dr.road, solid_ground=dr.terrain_collision or a.manual,
                   furniture=dr.furniture,
                   vehicle_files=(dr.vehicle_file, dr.engine_file, dr.transmission_file, dr.tire_file))
    car, route, path, pts = sim.car, sim.route, sim.path, sim.pts
    for line in sim.credits:
        print(line)
    print(f"{scene['tag']}: {'starting on' if a.manual else 'following'} road {route['road']} "
          f"({route['class']}, {route['length']} m)")
    end = path.GetPoint(path.GetNumPoints() - 1)
    v_ref = speed_profile(pts, dr.speed)

    step, render_every, settle = sim.STEP, 10, 1.0
    if a.manual:
        driver = veh.ChInteractiveDriver(car.GetVehicle())
        frame = step * render_every                  # keys are polled once per rendered frame
        driver.SetSteeringDelta(frame / 1.0)         # seconds from centre to full lock
        driver.SetThrottleDelta(frame / 1.0)         # seconds from idle to full throttle
        driver.SetBrakingDelta(frame / 0.3)
    else:
        driver = veh.ChPathFollowerDriver(car.GetVehicle(), path, "road", dr.speed)
        driver.GetSteeringController().SetLookAheadDistance(max(5.0, 0.5 * dr.speed))
        driver.GetSteeringController().SetGains(0.8, 0, 0)
        driver.GetSpeedController().SetGains(0.4, 0, 0)
    driver.Initialize()

    title = f"ryxsim {scene['tag']} - road {route['road']}" + (" (W/S/A/D)" if a.manual else "")
    if backend == "none":
        vis = None
    elif backend == "vsg":
        vis = veh.ChWheeledVehicleVisualSystemVSG()
        vis.SetWindowTitle(title)
        vis.SetWindowSize(1280, 800)
        vis.SetChaseCamera(*chase_camera(sim.body_box))
        vis.AttachVehicle(car.GetVehicle())
        vis.SetCameraVertical(chrono.CameraVerticalDir_Z)
        vis.Initialize()
    else:
        import pychrono.irrlicht  # noqa: F401
        vis = veh.ChWheeledVehicleVisualSystemIrrlicht()
        vis.SetWindowTitle(title)
        vis.SetWindowSize(1280, 800)
        vis.SetChaseCamera(*chase_camera(sim.body_box))
        vis.Initialize()
        vis.AddLightDirectional(70, 30)
        vis.AddSkyBox()
        vis.AttachVehicle(car.GetVehicle())
        vis.GetActiveCamera().setFarValue(1.5 * max(scene["extent"]))

    if vis is not None:
        vis.AttachDriver(driver)                     # routes key events to the interactive driver
    car.GetVehicle().EnableRealtime(vis is not None)
    k, max_err = 0, 0.0
    while vis is None or vis.Run():
        t = sim.time
        pos = car.GetVehicle().GetPos()
        if t > a.t_end or (not a.manual and t > 5 and (pos - end).Length() < 10.0):
            break
        if k % 50 == 0:      # lateral tracking error and curve speed, from the 2 m path samples
            dist = np.hypot(pts[:, 0] - pos.x, pts[:, 1] - pos.y)
            i = int(np.argmin(dist))
            max_err = max(max_err, float(dist[i]))
            v_set = float(v_ref[min(i + 3, len(v_ref) - 1)])
            if not a.manual:
                driver.SetDesiredSpeed(v_set)
                driver.GetSteeringController().SetLookAheadDistance(max(4.0, 0.5 * v_set))
        if k % 2500 == 0 and vis is None:
            print(f"t={t:6.1f}s  pos=({pos.x:7.1f}, {pos.y:7.1f}, {pos.z:6.1f})  "
                  f"v={car.GetVehicle().GetSpeed():5.2f} m/s")
        if vis is not None and k % render_every == 0:
            vis.BeginScene()
            vis.Render()
            vis.EndScene()
        inputs = driver.GetInputs()
        if t < settle:          # let the suspension settle before the path follower takes over
            inputs = veh.DriverInputs()
            inputs.m_braking = 1.0
        sim.step(step, inputs, driver)
        if vis is not None:
            vis.Synchronize(t, inputs)
            vis.Advance(step)
        k += 1
    pos = car.GetVehicle().GetPos()
    print(f"stopped at t={sim.time:.1f}s, pos=({pos.x:.1f}, {pos.y:.1f}, {pos.z:.1f})"
          + ("" if a.manual else f", {(pos - end).Length():.1f} m from path end, "
             f"max deviation from lane centre {max_err:.2f} m"))

