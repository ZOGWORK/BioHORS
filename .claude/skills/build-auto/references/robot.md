# This robot (BioHORS) for the build-auto workflow

Read this before step 3 of `SKILL.md`. It is the only place this robot's numbers come from, and
**none of them are measured yet**: every value below is a placeholder or was set from the SimLoop
model. Do not plan a real-field auto around them as if they were real (see `docs/TUNING.md`).

## Which robot file (2026-12-19)

- `zenith.json` points at **`autos/robot-v2.json`**, the V2 robot (frame 16.91 x 13.22 in, turret
  shooter, intake + transfer, one gate, flower bar, Foresight speeds MEASURED 2026-12-12). A NEW auto
  plans against V2 by default. Deploy copies it to the assets' `robot-v2.json`, which the V2 sim
  tests read.
- `two-tip` and `two-tip-blue` are V1 routes. They pin **`autos/robot.json` (V1)** in their own
  `"robot"` override, and the V1 sim tests read the assets' `robot.json`, which deploy no longer
  refreshes. Against V2 they fail `START_ILLEGAL`: the V2 back plate is 7.02 in behind the drive centre
  (V1: 7.8), so from the V1 start the robot is 0.79 in off the south wall.
- The Zenith runtime (`zenith/BioHorsZenithRobot`) still builds the V1 hardware (`BioHorsRobot`), so
  no Zenith auto runs on the V2 robot yet. The V2 robot's autos are the hand-written
  `auto/TwoTipV2Auto`, `OneTipV2Auto` and `CornerParkV2Auto`.

Everything below this section describes the **V1** robot.

## Intake archetype

- One intake across the FRONT (two motors, `intakeLeft` + `intakeRight`, run together).
  `autos/robot.json` mouth: 13.2 in wide (between the flower mech's side plates), 4.6 in deep, centre
  11.9 in ahead of the drive centre (MEASURED FROM CAD, docs/ROBOT_CAD.md). The body is wider (17.84 in)
  than the mouth, so pollen against a wall are only just reachable.
- Holds **4 pollen** (confirmed by the team; also G407). "Full" = 4.
- **No pollen sensor.** `holdingPiece` / `hopperFull` / `hopperEmpty` are an ESTIMATE
  (`zenith/PollenEstimate`): preload 4, +1 per 0.35 s of inward intake, minus each volley. Always give
  a `wait ... until hopperFull` a `timeoutS`.
- Flowers: nose (intake) to the flower's retrieval opening, centred on it, 0.5 in short of its foot.

## Launcher

- Pollen shooter (`shooterRight`) + pollen gate (`gateRight`); fixed, fires out of the robot's FRONT
  (`AimController.SHOOTER_FACING_OFFSET_RAD = 0`, NEEDS MEASUREMENT). A score pose must FACE the up
  cell (the sim counts a launch within 15 deg of the cell centre) as well as being in its quarter and
  outboard of its outer face.
- `score` count N: spin up (if not already), open the gate, feed with the intake for
  N x 0.4 s + 0.2 s, close the gate. The shooter is left spinning between volleys.

## Speeds (placeholders, kept equal in pedro/Constants and autos/robot.json)

- Top speed 60 in/s forward, 50 in/s strafe; decel 60 / 50 in/s^2 (PLACEHOLDER).
- `accelInPerS2` 220 and Zenith's settle were CALIBRATED FROM SIM (`zenith calibrate --write`).
- Turns on the spot are slower in the sim than Zenith estimates (Pedro's 3 deg heading tolerance).

## Rules this robot's autos follow

- **No mid-path markers.** Zenith v0.1.2's marker runner calls `Follower.curveCompletion()`, which
  Pedro 3.0.2 does not have. Start the intake with a command step before the path instead.
- **Turn on the spot, drive nose-first.** Big heading changes are 1 in "turn" path steps with a
  linear heading; the legs between them are `tangent` or `tangentReversed`. This keeps strafing
  under a fifth of the driving (the match test checks it).
- Do not turn next to a wall: this robot turns about its drive centre, and its far corner (the flower
  bar tip) is 16.8 in from it, so a turn on the spot needs the centre 16.8 in off every wall and
  structure.
- Plan in the field file's frame (walls at +/-72), where its pieces are placed. FIRST's CAD walls are at
  +/-70.67; the field file's garden pollen (x -70.6, radius 1.4) touch its -72 wall, so planning against
  70.67 would put them inside the wall. Which is right is a measure-on-the-field item (docs/TUNING.md 7),
  and any pose within about 1.5 in of a wall is listed there.
- Near a wall, keep the heading square to it: tilting the 22 in body even a few degrees swings the
  bar's corner 14.2 in x the angle toward the wall. The garden lane is reached by a short, slow
  sideways slide to x = -62.5 with the heading held at -90 deg, then a nose-in to x = -62.85, for
  this reason. The flower run-ins hold their heading too (a tangent heading turns a small sideways
  offset into a yaw that swings the mouth off the opening).
- The flower bar: `flowerBarDown` before collecting from a flower, `flowerBarStow` after. `score`
  lifts it clear of the shots by itself. The sim's flower model only pulls pollen while the bar's
  servo is really at DOWN.
- There is a hand-written twin of this auto, `auto/TwoTipStateMachineAuto` (Pedro paths and a
  state machine, no Zenith runtime). Its points are copied from this draft and `AutoPosesTest`
  fails if they drift: after changing the draft, copy the numbers into `auto/AutoPoses.java` and
  run `StateMachineAutoMatchTest` too.
- Tip rule: **8 pollen per tip** (team rule; `autos/field/biobuzz.field.json` rules.tipTable = [8],
  which deliberately differs from the season package's DSim table).

## The headless match (step 12)

```
./gradlew :TeamCode:testDebugUnitTest --tests "*ZenithAutoMatchTest*"
npx zenith sim two-tip --json        # same run through zenith.json's sim command
```

`TeamCode/src/test/java/org/firstinspires/ftc/teamcode/sim/`: `BioHorsSim` (fake hardware and
physics), `BiobuzzMatch` (pollen, flowers, hive cells, tips, launch legality, contact, strafing),
`TracedZenithAuto` (the deployed auto with Zenith's trace) and `ZenithAutoMatchTest` (RED twice with
identical logs, BLUE once, 30 s stop, AUTO-only score). RLOGs and traces go to `TeamCode/build/sim/`.

The match's scoring is a RULE (from the cell's quarter, outboard, facing it within 15 deg). There is
also a physics mode (`BiobuzzMatch.usePhysics()`): real balls from the CAD shooter exit
(`ShotModel`) into a physics hive (`BiobuzzHive`) that tips under 8 and spills.
`theAutoWithRealBallsInPhysics` runs the auto that way and reports (it asserts accounting, not a
score: the shot is not measured yet). Under any plausible shot the current score spots are too close
to the cells; see `docs/TUNING.md` 9a before re-planning where the robot scores.
