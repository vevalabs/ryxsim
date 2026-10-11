# Audi Q7 (2015), 3.0 TDI quattro

Second-generation Q7 (Typ 4M), 200 kW, 7 seats. Visual asset: OpenX `m1_audi_q7_2015` (release 20250821).

**Status: calibrated to published top-level data.** Mass, drivetrain ratios, aerodynamics and turning circle
follow AUDI AG technical data ([reference.json](reference.json)). Ride frequencies, damping and roll stiffness
are set to typical large-SUV targets (no published Q7 data found). Suspension hardpoints are still Chrono's generic
`audi` double wishbone, with tie-rods relocated for near-zero bump steer.

## Subsystems

| File | Chrono template | Notes |
|---|---|---|
| `Vehicle.json` | WheeledVehicle | 2 axles, front steering, AWD |
| `Chassis.json` | RigidChassis | |
| `DoubleWishboneFront.json` | DoubleWishbone | Tie-rods ahead of the axle ("forward steering mechanism"). Real car: five-link |
| `DoubleWishboneRear.json` | DoubleWishbone | Tie-rods behind the axle ("rearward track rod"). Real car: five-link |
| `AntirollBarFront.json`, `AntirollBarRear.json` | AntirollBarRSD | Audi lists anti-roll bars on both axles |
| `RackPinion.json` | RackPinion | Rack ahead of the front axle (subsystem rotated 180° about z) |
| `Driveline4WD.json` | ShaftsDriveline4WD | quattro; locking clutches engaged via `model.json` |
| `BrakeFront.json`, `BrakeRear.json` | BrakeSimple | |
| `Wheel.json` | Wheel | |
| `TMeasyTire.json` | TMeasyTire | 255/55 R19, load index 111 |
| `Engine.json` | EngineSimpleMap | 3.0 TDI, 200 kW / 600 N·m, map includes driveline losses |
| `Transmission.json` | AutomaticTransmissionShafts | 8-speed tiptronic with torque converter |

`model.json` also carries the aerodynamic drag and the differential locks, because Chrono::Vehicle JSON has no
entries for them.

## Parameter provenance

"Audi" means the AUDI AG technical data sheet (December 2014) in [reference.json](reference.json).

| Parameter | Value | Source |
|---|---|---|
| Axle positions (x) | +1.5542 / −1.4384 m, wheelbase 2.9926 m | OpenX mesh (Audi: 2.994 m) |
| Track width | 1.6608 m front and rear | OpenX mesh; kept so wheels sit in the arches (Audi: 1.679 / 1.691 m) |
| Wheel centre height, tire radius | 0.3934 m | OpenX mesh |
| Total mass | 2135 kg (chassis 1996.5 kg + suspension, anti-roll bars, wheels) | Audi EU unladen incl. driver. The xoma's 2550 kg is not used |
| Chassis COM | (0.08, 0, 0.68) m | Estimate |
| Chassis inertia | 746 / 3314 / 3563 kg·m² | Estimate for a large SUV, scaled with mass |
| Aerodynamics | Cd 0.325, A 2.86 m² | Audi (steel springs) |
| Suspension hardpoints | Chrono `audi_DoubleWishbone`, lateral coordinates × 1.0407 | Scaled to the Q7 track. Front tie-rods mirrored forward, upright point at y = 0.85 m for partial Ackermann |
| Tie-rod inner points | Front (0.2, 0.5331, −0.0959), rear (−0.2, 0.5122, −0.0963) m | **Optimized** with `vehicle_models.kinematics` for minimal bump steer: < 0.07° over ±100 mm (was 4° / 5.6° at −100 mm) |
| Springs | 130.7 / 152.65 kN/m front / rear (wheel rate 36.6 / 41.9 kN/m) | **Target** ride frequency 1.3 / 1.4 Hz (measured 1.29 / 1.39 Hz) |
| Spring free length | 0.5855 / 0.5732 m | Set so static ride height equals the mesh design height |
| Bump / rebound stops | Spring length 0.4617–0.5697 / 0.4622–0.5702 m | ≈ 95 mm bump, 110 mm rebound at the wheel. Estimate |
| Dampers | 8.88 / 9.51 kN·s/m | **Target** damping ratio 0.3 (measured heave ζ ≈ 0.25–0.33) |
| Anti-roll bars | Torsion 82 / 55 kN·m/rad (arm 0.30 m, links at y = ±0.62 m) | **Target** total roll stiffness ≈ 187 kN·m/rad (≈ 4°/g); measured 181.5 kN·m/rad, springs alone 95 |
| Steering | Pinion max angle 22.3° → 39.0° inner / 36.8° outer at lock | **Calibrated** to Audi's 12.4 m turning circle |
| Brake torque | 2800 / 1500 N·m per wheel (front / rear) | Sized for the xoma max deceleration of 8.5 m/s², 65/35 split |
| Engine map | 200 kW @ 3250–4250 rpm, 600 N·m @ 1500–3000 rpm | Audi ratings; curve shape between rated points is an estimate |
| Driveline efficiency | 0.90, applied to the full-throttle map | Typical value for an AWD automatic, **not fitted** |
| Gear ratios | 4.714 3.143 2.106 1.667 1.285 1.000 0.839 0.667, R 3.317 | Audi |
| Final drive | 2.848 | Audi |
| Torque converter | Stall ≈ 2200 rpm at 600 N·m, torque ratio 1.9 at stall | Estimate |
| Shift points | Up 4300 rpm, down 1500 rpm, 0.2 s latency | Estimate |
| Differentials | Centre locked (1000 N·m slip limit), axles locked (300 N·m slip limit) | Stand-in for Audi's self-locking centre differential and EDL; see below |
| Tire model | TMeasy from load index | Chrono default parameterization |

**Why the differentials are locked.** With all three differentials open, one wheel spins freely at launch
(slip ratio 4–6) and limits the drive torque of the whole car. The real car prevents this with its self-locking
centre differential and brake-based EDL. Chrono has neither, so the locking clutches approximate them. At a 2 m/s
full-lock turn they change the turning circle by less than 0.1 m.

## Comparison with public data

Measured with `python benchmarks/public_data.py` (flat rigid ground, μ = 0.9), 2026-09-29. "Before" is the
uncalibrated model from the same day.

| Quantity | Before | Model | Audi | Δ |
|---|---|---|---|---|
| Length [m] | 5.038 | 5.038 | 5.052 | −0.3 % |
| Height [m] | 1.748 | 1.748 | 1.741 | +0.4 % |
| Wheelbase [m] | 2.993 | 2.993 | 2.994 | −0.0 % |
| Track front / rear [m] | 1.661 / 1.661 | 1.661 / 1.661 | 1.679 / 1.691 | −1.1 % / −1.8 % |
| Mass [kg] | 2550 | 2135 | 2135 | 0.0 % |
| Static axle loads front / rear [kg] | 1275 / 1240 | 1083 / 1052 (50.7 % front) | — | — |
| 0–100 km/h [s] | 7.87 | 6.80 | 6.5 | +4.6 % |
| Top speed [km/h] | 249.9 | 240.6 (7th, 4021 rpm) | 234 | +2.8 % |
| Turning circle [m] | 13.49 ¹ | 12.42 | 12.4 | +0.1 % |
| Wheel angle at lock, inner / outer [°] | 34.7 / 37.3 | 39.0 / 36.8 | — | — |

¹ The "before" turning circle was measured on the inner wheel and understated the true value of about 16 m.

The mesh width includes mirrors (2.331 m), so it can't be compared with the published 1.968 m, which excludes
them. Static toe after settling is within ±0.05°.

### Braking

Full throttle up to speed, then full brake with throttle off (`--only braking`), 2026-09-29. Reference: Edmunds
2017 Q7 3.0T Prestige road test, 60–0 mph in 112 ft. That's the US petrol variant with air suspension, so only
roughly comparable.

| Quantity | Model | Reference | Δ |
|---|---|---|---|
| 100–0 km/h [m] | 41.0 (9.42 m/s² mean) | — | — |
| 60–0 mph [ft] | 126 (38.4 m) | 112 (34.1 m, ≈10.5 m/s²) | +12.4 % |
| Peak deceleration, 0.1 s average [m/s²] | 10.37 | 8.5 (xoma `maxDeceleration`) | not a measured value |
| Stability | yaw +4.4°, lateral offset 0.29 m, max pitch 3.4° | — | — |

- **Above about 35 km/h** the car brakes near peak grip (≈10 m/s², slip ≈ −0.08).
- **Below about 34 km/h** all four wheels lock and deceleration drops to ≈7.8 m/s². Locking starts as the gearbox
  downshifts to 1st, which adds engine drag. Chrono has no ABS, so nothing releases the brakes.
- **All wheels slip identically** because the locked differentials couple them. With open differentials
  (control run) the **rear wheels lock at 92 km/h and the car spins 52°**, with a stop of 45.3 m from 100 km/h.
  So the rear brake torque (1500 N·m per wheel, from a static 65/35 split) exceeds the rear grip available under
  load transfer (≈1000 N·m at 1 g). The differential locks currently hide this.

The remaining gaps are small and not tuned away. The launch still loses about 0.4 s while the engine spools up
from below idle (the simple engine map has no idle control). Top speed is slightly high because rolling resistance
is constant (TMeasy 0.01) and does not rise with speed.

### Suspension test

`python benchmarks/suspension.py --speeds 20 40`, 2026-09-29, envelope tire contact. Course: speed hump
(circular arc, 3.7 m × 75 mm), speed bump (0.6 m × 80 mm), 60 mm bump under the left wheels, 50 mm pothole under
the right wheels, 100 m ISO 8608 class C road. `--rates` measures wheel/tire rates and ride frequencies.

| Feature | Seat a_z peak 20 / 40 km/h [m/s²] | Max travel, struck wheel 20 / 40 km/h [mm] (bump / rebound) | Lift-off |
|---|---|---|---|
| Speed hump | 1.53 / 2.83 | +34 / −30, +47 / −73 | no (min 0.7 kN at 40 km/h) |
| Speed bump | 5.85 / 8.81 | +70 / −38, +76 / −29 | all wheels, both speeds |
| Left bump | 4.64 / 6.51 | +50 / −20, +52 / −12 | left wheels |
| Right pothole | 0.89 / 0.92 | +21 / −34, +15 / −40 | right wheels at 40 km/h |
| Class C road | RMS 0.48 / 0.71 | +22 / −19 | no; load coefficient 0.11 / 0.18, roll up to 2.5° |

Ride (`--rates`): 1.29 / 1.40 Hz front / rear (wheel rate 36.6 / 41.9 kN/m, tire rate ≈ 433 kN/m, sprung
corner mass 511 / 496 kg); body heave after the hump 1.32 Hz, damping ratio ≈ 0.26–0.29. Before the retune the
suspension ran at 2.56 / 2.57 Hz (spring rates inherited from Chrono's `audi` model).

Lift-off over the 80 mm bump comes from the profile itself: its steepest slope throws the wheel up at ≈2.3 m/s at
20 km/h. Unsprung mass is low (30 kg per corner; a real Q7 corner is likely 50–60 kg), which also makes wheel
hop lighter than on the real car.

**Earlier course results were invalid (fixed 2026-09-30).** The Python height-field terrain answered only
`GetHeight`/`GetNormal`. Chrono's single-point tire contact queries `GetProperties`, so it never saw the bumps, and
both contact modes got an uninitialized friction value. `InitializeTire` also reset the requested envelope contact
to single-point. The course log also had the travel sign inverted (+ was rebound). All four are fixed
(`vehicle_models.terrain.chrono_terrain`, `model.load`, `benchmarks/suspension.py`), and the table above is from
the corrected runs; the FMU reproduces it. Flat-ground benchmarks use Chrono's RigidTerrain and were not affected.

**Softening the springs exposed a bump-steer loop.** With the inherited tie-rod geometry the wheels toed up to
4–5.6° at 100 mm rebound. Launch torque rolled the body, the roll steered the wheels, and the car drove circles at
8 m/s² with the steering centred (top speed fell to 177 km/h). Relocating the tie-rod inner points
(`vehicle_models.kinematics`, checked against Chrono within about 1°) removed it: toe now stays within ±0.04° at
full throttle, and `tests/test_kinematics.py` guards the geometry.

## Open items

- Replace the scaled generic suspension with a Q7 five-link front and rear, fitted to published kinematics.
- Verify COM height and inertia; find published axle loads or weight distribution.
- Engine idle control, or an `EngineShafts` model with inertia.
- Tire data (Pac02 `.tir` for 255/55 R19 or 255/60 R18); speed-dependent rolling resistance.
- An EDL-style controller instead of permanently engaged axle clutches.
- Suspension: published Q7 spring, damper and anti-roll-bar data; realistic unsprung mass (≈50–60 kg per corner);
  asymmetric (bump/rebound) dampers.
- Launch rolls the body ≈3° for about a second, which is more than a real car. Chrono's shaft driveline appears to
  react more than the engine torque on the body; not investigated further.
- Braking: an ABS model (per-wheel slip control), and a brake balance sized for dynamic axle loads (EBD). Rear
  brake torque is currently too high.
- Steering ratio (Audi: 15.8). Chrono's steering input is normalized, so this needs a steering-wheel angle mapping.

## Attribution

- `DoubleWishboneFront.json`, `DoubleWishboneRear.json` and `RackPinion.json` are derived from Project Chrono
  `data/vehicle/audi/json`, and the anti-roll bar files from `data/vehicle/generic/antirollbar` (BSD-3-Clause, © Project Chrono developers).
- Visual asset: see `parts.json` in the asset cache (MPL-2.0 AND CC-BY-4.0; original model © 2019 razor24,
  CC-BY-4.0).
