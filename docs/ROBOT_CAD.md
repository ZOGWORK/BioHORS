# Robot geometry from CAD

Source: `33950 Robot.step` (Onshape export, Oct 27, 61 MB), read with OpenCascade (XCAF) part by
part. Every number below is labelled **MEASURED FROM CAD** in the files that use it. CAD can be out
of date with the real robot, so each one still wants a tape-measure check (`docs/TUNING.md` section 6).

## Frames

The STEP's own frame has the intake at -x and the shooters at +x, the nectar side at -y, and the
floor at z = -1.105 in. The robot frame used everywhere else (Pedro, Zenith, the sim) is:

| Robot frame | From CAD |
|---|---|
| forward | 1.735 - cadX (the drive centre is at cadX = 1.735) |
| left | -cadY |
| up | cadZ + 1.105 |

## Numbers

| What | Value | Used in |
|---|---|---|
| Overall box | 22.0 x 17.84 x 14.9 in (long x wide x high) | `autos/robot.json` footprint, height |
| Flower bar tip | 14.2 in ahead of the drive centre | footprint, `centreOfRotationIn` (-3.2 in) |
| Frame front / back | 9.6 in ahead / 7.8 in behind | start pose: centre 7.8 in off the wall |
| Drive wheels | 104 mm, at forward +5.2 / -5.2 in, left +/-6.48 in | sim: wheel base 10.39, track width 12.96 |
| Pinpoint | forward -5.2, left -0.32 in | (reference) |
| X (forward) pod wheel | 2.84 in to the right of the drive centre | CAD value; `pedro/Constants` now has the Pinpoint Tuner's -0.031 |
| Y (strafe) pod wheel | on the centreline, in the X pod's column: 5.1 in behind the drive centre (APPROX, from a top-view screenshot of the updated CAD, 2026-11-01) | CAD value; `pedro/Constants` now has the Pinpoint Tuner's -4.655 |
| Intake mouth | 13.2 in wide (between the flower mech side plates), 4.6 in deep, centre 11.9 in ahead | `autos/robot.json` intake mouth |
| Flower mech bar | 0.8 to 1.5 in above the floor, built to slide into a flower's retrieval opening | flower pickup poses |
| Shooters | nectar on the left, pollen on the right, one motor each, 1:1 | `MechanismConstants` |
| Flywheels | 72 mm Rhino wheel (radius 1.42 in) plus a 60 mm steel flywheel, axle about 10.5 in up | shot model (next PR) |
| Shot exit | forward over the intake, about 12 in up; pollen ramp about 44 deg, nectar hood about 49 deg | shot model (next PR) |
| Gate servo | nectar side | (reference) |

## Open questions for the team

1. **Start size.** With the flower bar out the robot is 22 in long, over an 18 in start box. Does the
   flower mech fold in for the start? If it does, `startIn` becomes the 17.44 in frame.
2. **Y pod.** The updated CAD shows the strafe pod, but only a screenshot was read, so `yPodOffset`
   (-5.1 in) is APPROX. Measure it in Onshape, or confirm it with the Pinpoint Tuner.
3. **Flower bar into the foot.** The bar is built to enter the retrieval opening, but the field file
   treats the foot as solid, so the auto stops the bar 0.5 in short. Find the seated pose on a real field.

## Re-reading the STEP

The reader is a short OCP (cadquery-ocp) script: load with `STEPCAFControl_Reader` (names on), walk
the XCAF label tree applying each instance's location, and write each part's name path and world
bounding box. Loading the 61 MB file takes about 90 s; gmsh's STEP import hangs on it.

## V2 ("Main Brobot.step", 2026-12-03)

Read with OCP (cadquery-ocp): 871 parts, each placed by its assembly transform. The CAD frame has
+Z up; the robot's forward is CAD +X, its left CAD +Y. Inches, MEASURED FROM CAD unless marked.

| What | Value | Where it is used |
|---|---|---|
| Wheels (4 x 104 mm mecanum) | CAD x 2.05 / 11.50, y 1.23 / 10.97 | drive centre = their middle, CAD (6.775, 6.10) |
| Wheel base, track width | 9.45, 9.74 | `BioHorsV2Sim` drivetrain |
| Frame front / back / half-width | 9.89 / 7.02 / 6.61 from the drive centre | `V2AutoPoses`, `robot-v2.json`, the videos |
| Height | 14.37 | `robot-v2.json` |
| Turret (100 T ring) centre | 0.21 behind the drive centre, on the centreline | `V2Constants.TURRET_X_OFFSET_IN` |
| Pinpoint pods (4-bar) | (fwd 1.55, left +4.75) and (fwd 1.64, left -4.66) | `pedro/Constants` now uses the Pedro Pinpoint Tuner's MEASURED xPodOffset -4.683, yPodOffset +0.589, Y pod REVERSED (2026-12-06): the X (forward) pod is the right-hand one, the other way round from the bottom-view guess (xPodOffset 4.75, yPodOffset 1.64) |
| Flower servos | 6.92 ahead, as on V1 | the bar tip down is taken as V1's 14.19 (APPROX) |
| Flywheel (72 mm Rhino wheel) | centre 11.26 above the floor | the shot's exit height in `BioHorsV2Sim` |
| Hood | a Speed Servo on 50 T gears in the CAD; the servo was removed (2026-12-08) and the hood is built FIXED | `V2Constants.HOOD_MIN_DEG` 18 deg (SET FROM SIM, NEEDS MEASUREMENT); the servo positions stay PLACEHOLDER |
| Compression | 3.45 mm (0.136 in, 4.9 % of the 71.12 mm ball) against the 72 mm wheel. SET BY HAND: the team's "Compression Master Sketch" (Onshape, 2026-12-03). The hood's 50 T gear is on the flywheel axle, so the hood swings about the wheel and the compression should not change with the hood angle (check it at both ends). Not modelled in the sim: it is one of the things behind `ShotModel.GRIP_EFFICIENCY` | the shot's real exit speed (film a shot) |

The hood angle is measured from vertical, as the team does: V1's 15 deg hood launched at 75 deg from
the floor; V2's fixed hood, 18 deg, launches at 72 deg (the old servo hood's lowest, 22 deg, launched at 68).

Hood sweep in physics (`V2HoodSweepTest`, 2026-12-03): single balls from the V2 auto's shooting
spots (preload, lined up at flower 1 for both north volleys, the south spot), then the whole auto. The whole auto
scores 16 from 22 to 30 deg; from 32 deg on no one speed seats from every spot. 24 deg has the widest
window (198-222 in/s). With the servo gone the hood is fixed; the team chose from 16-19 deg, and the
sweep (2026-12-09) picked 18: each degree up needs about 4 in/s less from the far wall corner and
widens the one speed that scores from all three spots (16: 4, 17: 6, 18: 8, 19: 10 in/s wide), and 19
cannot score from 36 in out. The auto fires 210 in/s, the middle of 18 deg's 206-214. Speeds become rpm through the grip (`ShotModel.GRIP_EFFICIENCY`), still a PLACEHOLDER:
film a shot before trusting `V2Constants.AUTO_SHOOTER_RPM`.

AdvantageScope model (`advantagescope/Robot_BioHORS_V2`, `step_to_glb_v2.py`): robot frame forward =
cadX - 6.775, left = cadY - 6.10, up = cadZ + 4.292 (the rollers' lowest point). Joints: turret
(fwd -0.209, up 7.931, about +z), flywheel (fwd -0.756, up 11.261, about its axle, riding the turret),
flower bar (fwd 7.483, up 5.197, about +y; the CAD shows it STOWED).

## The adjustable hood ("Main Zeke V3.step", 2026-12-24)

Same CAD frame, drive centre and turret centre as V2 above. The export has the turret turned -16.91 deg
and the hood at 25.0 deg. Inches, MEASURED FROM CAD unless marked.

| What | Value | Where it is used |
|---|---|---|
| Flywheel axle | 0.594 behind the turret pivot, 11.314 above the floor | `ShotModel.adjustableExit`, `RlogTelemetry.V3_FLYWHEEL_JOINT_IN` |
| Compression | 1.85 mm: 72 mm wheel, hood face 105.27 mm from its axle, 71.12 mm pollen | the same at every angle: the hood swings about the wheel's axle |
| Hood range | 15 to 25 deg back from vertical (SPEC, the team) | `V2Constants.HOOD_STEEP_DEG`, `HOOD_FLAT_DEG` |
| Hood gears | 54 T on 54 T, 1:1, from a servo above the wheel | `V2Constants.HOOD_POS_AT_15 / _25` (PLACEHOLDER: the horn's position is not in the CAD) |
| Ball exit | at 25 deg: 1.93 forward of the pivot, 10.14 up; at 15 deg: 2.09, 10.59 (APPROX: it leaves at the hood's end) | the shot table's physics (`ShotTableTest`) |

The ball goes up the wheel's FRONT, between wheel and hood. The older shooter sent it over the top, so
this wheel turns the other way. Two 6000 rpm
motors, facing opposite ways, both drive the wheel 1:1 (the team, 2026-12-24; the drive is not in the CAD).

3D model: `advantagescope/Robot_BioHORS_V3` (`step_to_glb_v3.py`, then `decimate_glb.py`: `model.glb` 5 mm,
`model_2.glb` 2.5 mm, `model_0.glb` 1.5 mm). The turret and flower bar joints are
V2's; the flywheel's moved to fwd -0.803, up 11.314 (V2: -0.756, 11.261), and the hood swings about that axle.
