# Fiat Ducato (2014), Kastenwagen 30 L1H1 130 MultiJet Comfort-Matic

Third-generation Ducato (X250/290) after the 2014 facelift (Euro 5+): a panel van with a short wheelbase and
low roof, 96 kW diesel, front-wheel drive, 3.0 t gross weight. Visual asset: OpenX `n1_fiat_ducato_2014` (release
20250821). Its proportions (5.00 m long, 3.0025 m wheelbase, 2.245 m high) match the L1H1 van.

The Comfort-Matic automated gearbox is modelled instead of the standard 6-speed manual, because `drive` and the
benchmarks steer with throttle, brake and steering only, and nothing shifts a manual gearbox.

**Status: calibrated to published top-level data.** Mass, drivetrain ratios, turning circle and top speed follow
Fiat Professional's technical data ([reference.json](reference.json)). Fiat publishes no acceleration figure.
Ride frequencies, damping and roll stiffness are set to typical unladen-van targets. The suspension hardpoints are
the Q7 model's, scaled to this track.

## Subsystems

| File | Chrono template | Notes |
|---|---|---|
| `Vehicle.json` | WheeledVehicle | 2 axles, front steering, front-wheel drive |
| `Chassis.json` | RigidChassis | |
| `DoubleWishboneFront.json` | DoubleWishbone | Real van: MacPherson strut with wishbones and anti-roll bar |
| `DoubleWishboneRear.json` | DoubleWishbone | Real van: rigid axle on parabolic leaf springs, no anti-roll bar |
| `AntirollBarFront.json` | AntirollBarRSD | |
| `RackPinion.json` | RackPinion | Rack ahead of the front axle (subsystem rotated 180° about z) |
| `Driveline2WD.json` | ShaftsDriveline2WD | Front axle, open differential |
| `BrakeFront.json`, `BrakeRear.json` | BrakeSimple | 280 mm discs front and rear |
| `Wheel.json` | Wheel | 15-inch |
| `TMeasyTire.json` | TMeasyTire | 215/70 R15C, load index 109 |
| `Engine.json` | EngineSimpleMap | 2.3 MultiJet II, 96 kW / 320 N·m, map includes driveline losses |
| `Transmission.json` | AutomaticTransmissionShafts | Comfort-Matic 6-speed; its clutch is approximated by a slipping coupling, see below |

`model.json` also carries the aerodynamic drag, because Chrono::Vehicle JSON has no entry for it. The differential
is open, so `model.json` has no differential locks.

## Parameter provenance

"Fiat" means Fiat Professional's *Technische Daten – Der neue Fiat Ducato Warentransport* in
[reference.json](reference.json).

| Parameter | Value | Source |
|---|---|---|
| Axle positions (x) | +1.5421 / −1.4604 m, wheelbase 3.0025 m | OpenX mesh (Fiat: 3.000 m) |
| Track width | 1.796 m front and rear | OpenX mesh (Fiat: 1.810 / 1.790 m) |
| Wheel centre height, tire radius | 0.3504 m | OpenX mesh (215/70 R15C nominal: 0.341 m) |
| Total mass | 1860 kg (chassis 1752 kg + suspension, anti-roll bar, wheels) | Fiat, ready to drive with driver, fuel and spare wheel. ADAC lists 1935 kg; the xoma's 1950 kg is not used |
| Chassis COM | (0.38, 0, 0.72) m → 60.8 % on the front axle | Estimate for an unladen front-drive van; Fiat publishes only axle load limits (1630 / 1650 kg) |
| Chassis inertia | 880 / 3026 / 3067 kg·m² | The Q7's, scaled with mass and with length, width and height squared |
| Driver position | (0.71, 0.554, 1.83) m | Estimate: 0.4 m behind and above the OpenX steering wheel (the asset's eye point is unset) |
| Aerodynamics | Cd 0.31, A 4.08 m² | Cd: RAC review of the 2011–2014 Ducato. A: projected area of the OpenX body mesh, mirrors included |
| Suspension hardpoints | Q7 model, lateral coordinates × 1.0815 | Scaled to the mesh track. Bump steer < 0.06° over ±100 mm without retuning the tie-rods |
| Springs | 144.9 / 176.6 kN/m front / rear (wheel rate 40.4 / 47.9 kN/m) | **Target** ride frequency 1.3 / 1.8 Hz unladen; the rear is stiff for payload (measured 1.31 / 1.78 Hz) |
| Spring free length | 0.5841 / 0.5499 m | Set so the springs sit at their design length at rest (as in the Q7 model) |
| Bump / rebound stops | Spring length 0.4635–0.5715 m | Same travel as the Q7 model. Estimate |
| Dampers | 10.14 / 8.86 kN·s/m | **Target** damping ratio 0.3 (measured heave ζ ≈ 0.26–0.45) |
| Anti-roll bar | Front only, torsion 25 kN·m/rad (arm 0.30 m, links at y = ±0.6705 m) | **Target** roll gradient ≈ 4°/g unladen, softer than the cars; measured 4.0°/g (Q7: 3.4°/g with the same test) |
| Steering | Pinion max angle 25.0° → 44.8° inner / 41.3° outer at lock | **Calibrated** to Fiat's 11.4 m turning circle (L1) |
| Brake torque | 2680 / 450 N·m per wheel (front / rear) | 86/14 split: near the ideal split at 0.9 g for an unladen van with 61 % front load and a 0.72 m COM. A 80/20 split locked the rear wheels and spun the van (yaw 26°); the real van's EBD prevents this |
| Engine map | 96 kW @ 3600 rpm, 320 N·m @ 1800 rpm | Fiat ratings; curve shape around the rated points is an estimate |
| Driveline efficiency | 0.90, applied to the full-throttle map | Same as the car models, **not fitted** |
| Gear ratios | 4.167 2.350 1.462 0.955 0.695 0.552, R 4.083 | Fiat (Comfort-Matic) |
| Final drive | 4.222 | Fiat (Comfort-Matic, non-Maxi) |
| Clutch | Coupling that slips the engine at ≈ 1800 rpm at full torque, locks up near speed ratio 1, torque ratio 1 | Stand-in for the automated single-plate clutch. Estimate |
| Shift points | Up 3900 rpm, down 1400 rpm, 0.6 s latency | Estimate; the long latency is the automated clutch's torque interruption |
| Differential | Open | Fiat lists no limited-slip or EDL as standard |
| Tire model | TMeasy from load index | Chrono default parameterization |

## Comparison with public data

Measured with `python benchmarks/public_data.py n1_fiat_ducato_2014` (flat rigid ground, μ = 0.9), 2026-10-11.

| Quantity | Model | Fiat | Δ |
|---|---|---|---|
| Length [m] | 4.999 | 4.963 | +0.7 % |
| Height [m] | 2.245 | 2.254 | −0.4 % |
| Wheelbase [m] | 3.002 | 3.000 | +0.1 % |
| Track front / rear [m] | 1.796 / 1.796 | 1.810 / 1.790 | −0.8 % / +0.3 % |
| Mass [kg] | 1860 | 1860 | 0.0 % |
| Static axle loads front / rear [kg] | 1132 / 729 (60.8 % front) | — (limits 1630 / 1650) | — |
| 0–100 km/h [s] | 14.32 | — (not published) | — |
| Top speed [km/h] | 158.4 (5th, 3894 rpm) | 155 | +2.2 % |
| Turning circle [m] | 11.44 | 11.4 | +0.3 % |
| Wheel angle at lock, inner / outer [°] | 44.8 / 41.3 | — | — |

The mesh width includes mirrors (2.508 m), so it can't be compared with the published 2.050 m, which excludes
them.

**Top speed** uses the published Cd of 0.31 unchanged; it was not fitted. The van reaches it in 5th gear, just
below the 3900 rpm upshift point, so it never engages 6th. Speed-dependent rolling resistance would bring it
closer to Fiat's figure, as on the Q7.

**0–100 km/h:** shifts at 28, 50, 81 and 125 km/h; each shift interrupts the drive for 0.6 s.

### Braking

Full throttle up to speed, then full brake with throttle off (`--only braking`), 2026-10-11. No published braking
distance was found for this van.

| Quantity | Model |
|---|---|
| 100–0 km/h [m] | 42.9 (8.99 m/s² mean) |
| 60–0 mph [ft] | 132 |
| Peak deceleration, 0.1 s average [m/s²] | 10.26 (xoma `maxDeceleration` 7.0 is not a measured value) |
| Stability, 100–0 km/h | yaw +0.8°, lateral offset 0.07 m, max pitch 2.6° |

The front wheels lock below about 45 km/h: Chrono has no ABS.

### Suspension test

`python benchmarks/suspension.py n1_fiat_ducato_2014 --speeds 20 40`, 2026-10-11, envelope tire contact, same
course as the Q7 model. Unladen.

| Feature | Seat a_z peak 20 / 40 km/h [m/s²] | Lift-off |
|---|---|---|
| Speed hump | 2.26 / 4.57 | rear wheels at 40 km/h |
| Speed bump | 7.77 / 11.39 | all wheels, both speeds |
| Left bump | 5.72 / 7.34 | left wheels |
| Right pothole | 0.85 / 1.23 | rear right at 20, both right at 40 km/h |
| Class C road | RMS 0.55 / 0.73 | no; load coefficient 0.13 / 0.23 (rear), roll up to 2.4° |

Ride (`--rates`): 1.31 / 1.78 Hz front / rear (wheel rate 40.4 / 47.9 kN/m, tire rate ≈ 392 kN/m, sprung corner
mass 542 / 341 kg, unsprung 24 kg). Body heave after the hump: 1.44–1.94 Hz, damping ratio ≈ 0.26–0.45. The stiff,
lightly loaded rear lifts off over the hump at 40 km/h, as an empty van's would.

## Open items

- Replace the scaled double wishbones with a MacPherson front and a leaf-spring rigid rear axle (Chrono
  `MacPhersonStrut` and `LeafspringAxle` or `SAELeafspringAxle`).
- Payload: a laden variant (Fiat's 1140 kg payload) with its axle loads, and load-dependent brake balance.
- Verify the weight distribution, COM height and inertia; find the published unladen axle loads.
- The Comfort-Matic clutch and shift logic (launch, creep, shift timing) are approximated by a torque converter
  map.
- Tire data for 215/70 R15C (a light-truck tire); speed-dependent rolling resistance.
- ABS, EBD, and the optional Traction+ system.

## Attribution

- The suspension, steering and anti-roll bar files are scaled from the Q7 model's, which derive from Project Chrono
  `data/vehicle/audi/json` and `data/vehicle/generic/antirollbar` (BSD-3-Clause, © Project Chrono developers).
- Data: Fiat Professional technical data (reference.json); RAC review (drag coefficient).
- Visual asset: see `parts.json` in the asset cache (MPL-2.0 AND CC-BY-4.0; original model © 2019 razor24,
  CC-BY-4.0).
