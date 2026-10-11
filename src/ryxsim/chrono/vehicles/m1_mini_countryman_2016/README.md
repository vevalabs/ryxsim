# MINI Countryman (F60, 2017), Cooper SD ALL4 Automatic

Second-generation Countryman (F60), 140 kW diesel, ALL4 all-wheel drive, 8-speed Steptronic. Visual asset:
OpenX `m1_mini_countryman_2016` (release 20250821). Its proportions (4.31 m long, 2.676 m wheelbase, 0.683 m wheels)
match the F60, which was presented in late 2016. The Cooper SD ALL4 Automatic is modelled because BMW publishes a
complete data sheet for it, and its drivetrain matches the Q7 model: a diesel engine, a torque-converter automatic,
and all-wheel drive.

**Status: calibrated to published top-level data.** Mass, drivetrain ratios, aerodynamics and turning circle
follow the BMW Group technical data ([reference.json](reference.json)). Ride frequencies, damping and roll stiffness
are set to typical compact-crossover targets, firmer than the Q7. Suspension hardpoints are the Q7 model's,
scaled to this track.

## Subsystems

| File | Chrono template | Notes |
|---|---|---|
| `Vehicle.json` | WheeledVehicle | 2 axles, front steering, AWD |
| `Chassis.json` | RigidChassis | |
| `DoubleWishboneFront.json` | DoubleWishbone | Real car: single-joint MacPherson strut |
| `DoubleWishboneRear.json` | DoubleWishbone | Real car: multilink |
| `AntirollBarFront.json`, `AntirollBarRear.json` | AntirollBarRSD | |
| `RackPinion.json` | RackPinion | Rack ahead of the front axle (subsystem rotated 180° about z) |
| `Driveline4WD.json` | ShaftsDriveline4WD | ALL4; locking clutches engaged via `model.json` |
| `BrakeFront.json`, `BrakeRear.json` | BrakeSimple | |
| `Wheel.json` | Wheel | 7.5J × 17 |
| `TMeasyTire.json` | TMeasyTire | 225/55 R17, load index 97 |
| `Engine.json` | EngineSimpleMap | 2.0 diesel (B47), 140 kW / 360 N·m, map includes driveline losses |
| `Transmission.json` | AutomaticTransmissionShafts | 8-speed Steptronic with torque converter |

`model.json` also carries the aerodynamic drag and the differential locks, because Chrono::Vehicle JSON has no
entries for them.

## Parameter provenance

"BMW" means the BMW Group media information *MINI Countryman 09/2018, Technical specifications* in
[reference.json](reference.json).

| Parameter | Value | Source |
|---|---|---|
| Axle positions (x) | +1.3266 / −1.3492 m, wheelbase 2.6758 m | OpenX mesh (BMW: 2.670 m) |
| Track width | 1.515 m front and rear | OpenX mesh; kept so the wheels sit in the arches (BMW: 1.563 / 1.565 m) |
| Wheel centre height, tire radius | 0.3415 m | OpenX mesh (225/55 R17 nominal: 0.340 m) |
| Total mass | 1650 kg (chassis 1538 kg + suspension, anti-roll bars, wheels) | BMW EU unladen incl. driver. The xoma's 1500 kg is not used |
| Chassis COM | (0.25, 0, 0.56) m → 59.1 % on the front axle | Estimate for a transverse-engine, front-drive-based car; BMW publishes only axle load limits (1130 / 1070 kg) |
| Chassis inertia | 478 / 1868 / 2035 kg·m² | The Q7's, scaled with mass and with length, width and height squared |
| Driver position | (0, 0.42, 1.30) m | OpenX `Grp_Eyepoint_0` |
| Aerodynamics | Cd 0.33, A 2.40 m² | BMW |
| Suspension hardpoints | Q7 model, lateral coordinates × 0.9122 | Scaled to the mesh track. Bump steer stays < 0.08° over ±100 mm without retuning the tie-rods |
| Springs | 158.6 / 121.3 kN/m front / rear (wheel rate 43.4 / 32.9 kN/m) | **Target** ride frequency 1.45 / 1.55 Hz (measured 1.45 / 1.56 Hz) |
| Spring free length | 0.5653 / 0.5591 m | Set so the springs sit at their design length at rest (as in the Q7 model) |
| Bump / rebound stops | Spring length 0.4599–0.5679 m | Same travel as the Q7 model. Estimate |
| Dampers | 9.72 / 7.08 kN·s/m | **Target** damping ratio 0.3 (measured heave ζ ≈ 0.24–0.32) |
| Anti-roll bars | Torsion 62 / 32 kN·m/rad (arm 0.30 m, links at y = ±0.566 m) | **Target** roll gradient ≈ 3°/g, firmer than the Q7; measured 3.2°/g (Q7: 3.4°/g with the same test) |
| Steering | Pinion max angle 22.0° → 37.8° inner / 36.8° outer at lock | **Calibrated** to BMW's 11.4 m turning circle |
| Brake torque | 2300 / 575 N·m per wheel (front / rear) | 80/20 split, near the ideal split at 0.9 g for 59 % front load and a 0.56 m COM height. Sized to lock the fronts at μ = 0.9 |
| Engine map | 140 kW @ 4000 rpm, 360 N·m @ 1500–2750 rpm | BMW ratings; curve shape between rated points and above 4000 rpm is an estimate |
| Driveline efficiency | 0.90, applied to the full-throttle map | Same as the Q7 model, **not fitted** |
| Gear ratios | 5.519 3.184 2.050 1.492 1.235 1.000 0.801 0.673, R 4.221 | BMW |
| Final drive | 2.851 | BMW |
| Torque converter | Stall ≈ 2100 rpm at full torque, torque ratio 1.9 at stall | The Q7 map scaled to 360 N·m. Estimate |
| Shift points | Up 4500 rpm, down 1500 rpm, 0.2 s latency | Estimate |
| Differentials | Centre locked (1000 N·m slip limit), axles locked (300 N·m slip limit) | Stand-in for the ALL4 hang-on clutch and EDLC; see below |
| Tire model | TMeasy from load index | Chrono default parameterization |

**ALL4 and the differential locks.** ALL4 is front-wheel drive in normal driving. An electrohydraulic hang-on
clutch at the rear axle sends torque to the rear wheels when needed, and EDLC brakes a spinning front wheel
(BMW press material, 01/2017). Chrono has neither, so the model uses the same stand-in as the Q7: slip-limited
locking clutches, engaged permanently. At launch and in hard cornering this is close to the real car, which closes
the clutch then. In steady cruising the model sends more torque to the rear axle than the real car does.

## Comparison with public data

Measured with `python benchmarks/public_data.py m1_mini_countryman_2016` (flat rigid ground, μ = 0.9), 2026-10-11.

| Quantity | Model | Reference | Δ |
|---|---|---|---|
| Length [m] | 4.308 | 4.299 | +0.2 % |
| Height [m] | 1.587 | 1.557 | +2.0 % |
| Wheelbase [m] | 2.676 | 2.670 | +0.2 % |
| Track front / rear [m] | 1.515 / 1.515 | 1.563 / 1.565 | −3.1 % / −3.2 % |
| Mass [kg] | 1650 | 1650 | 0.0 % |
| Static axle loads front / rear [kg] | 973 / 674 (59.1 % front) | — (limits 1130 / 1070) | — |
| 0–100 km/h [s] | 7.87 | 7.6 | +3.6 % |
| Top speed [km/h] | 224.0 (7th, 4135 rpm) | 218 | +2.7 % |
| Turning circle [m] | 11.41 | 11.4 | +0.0 % |
| Wheel angle at lock, inner / outer [°] | 37.8 / 36.8 | — | — |

The mesh width includes mirrors (1.975 m), so it can't be compared with the published 1.822 m, which excludes
them. The xoma's performance block (55 m/s, 1500 kg) is generic and not used.

The gaps follow the Q7 model's. The launch loses a few tenths while the engine spools up from below idle, and the
top speed runs high because rolling resistance stays constant with speed.

### Braking and handling

The only published braking and skidpad figures found are from Car and Driver's 2017 test of a **Cooper S ALL4**:
the petrol model, with a manual gearbox, on 18-inch all-season run-flat tires. They are therefore only roughly
comparable.

| Quantity | Model | Reference | Δ |
|---|---|---|---|
| 100–0 km/h [m] | 41.2 (9.36 m/s² mean) | — | — |
| 70–0 mph [ft] | 170 | 176 (Car and Driver) | −3.6 % |
| Peak deceleration, 0.1 s average [m/s²] | 10.68 | 8.0 (xoma `maxDeceleration`) | not a measured value |
| 300-ft skidpad [g] | 0.87 | 0.86 (Car and Driver) | +1.2 % |
| Roll gradient, ay < 0.4 g [°/g] | 3.2 | — | — |
| Stability, 100–0 km/h | yaw +4.9°, lateral offset 0.32 m, max pitch 2.8° | — | — |

- **All four wheels lock below about 29 km/h**, as on the Q7: Chrono has no ABS, and the locked differentials
  couple the wheels.
- **Open-differential control run:** with all three differentials open, the car stops from 100 km/h in 42.5 m,
  with the front wheels locking below 45 km/h. It stays straight: yaw 0.08°, lateral offset 0.04 m. So the 80/20
  brake split doesn't overbrake the rear axle, unlike the Q7 model's.

Skidpad: steady state on a 45.72 m radius, speed ramped slowly, with a path controller keeping the car within 1 m
of the circle. Roll gradient: a fixed-steer ramp, fit below 0.4 g.

### Suspension test

`python benchmarks/suspension.py m1_mini_countryman_2016 --speeds 20 40`, 2026-10-11, envelope tire contact, same
course as the Q7 model.

| Feature | Seat a_z peak 20 / 40 km/h [m/s²] | Max travel, struck wheel 20 / 40 km/h [mm] (bump / rebound) | Lift-off |
|---|---|---|---|
| Speed hump | 1.63 / 3.11 | +29 / −27, +41 / −70 | no (min 0.4 kN at 40 km/h) |
| Speed bump | 8.14 / 11.95 | +68 / −45, +71 / −42 | all wheels, both speeds |
| Left bump | 5.74 / 7.82 | +52 / −22, +56 / −16 | left wheels |
| Right pothole | 0.95 / 1.57 | +22 / −35, +14 / −37 | rear right at 20, both right at 40 km/h |
| Class C road | RMS 0.51 / 0.76 | +19 / −14, +20 / −16 | no; load coefficient 0.12 / 0.22, roll up to 2.6° |

Ride (`--rates`): 1.45 / 1.56 Hz front / rear (wheel rate 43.4 / 32.9 kN/m, tire rate ≈ 350 kN/m, sprung corner
mass 463 / 314 kg, unsprung 23 kg). Body heave after the hump: 1.43–1.49 Hz, damping ratio ≈ 0.24–0.32. The car
rides firmer than the Q7 model (seat peaks 5–40 % higher, 70 % over the pothole at 40 km/h), as expected for a
lighter car with higher ride frequencies.

## Open items

- Replace the scaled double wishbones with a MacPherson front (Chrono `MacPhersonStrut`) and a multilink rear.
- Verify the weight distribution, COM height and inertia.
- An ALL4-style hang-on clutch and EDLC controller instead of permanently engaged locks. The real car is front-drive
  when cruising.
- Tire data for 225/55 R17; speed-dependent rolling resistance.
- Engine idle control, as for the Q7 model.
- ABS.
- Steering ratio (BMW: 14.0). Chrono's steering input is normalized, so this needs a steering-wheel angle mapping.

## Attribution

- The suspension, steering and anti-roll bar files are scaled from the Q7 model's, which derive from Project Chrono
  `data/vehicle/audi/json` and `data/vehicle/generic/antirollbar` (BSD-3-Clause, © Project Chrono developers).
- Data: BMW Group PressClub media information (reference.json); Car and Driver, "2017 Mini Cooper S Countryman
  All4 Manual" test (braking, skidpad).
- Visual asset: see `parts.json` in the asset cache (MPL-2.0 AND CC-BY-4.0; original model © 2019 razor24,
  CC-BY-4.0).
