# This robot (BioHORS) for the build-auto workflow

Read this before step 3 of `SKILL.md`. It is the only place this robot's numbers come from, and
**none of them are measured yet**: every value below is a placeholder or was set from the SimLoop
model. Do not plan a real-field auto around them as if they were real (see `docs/TUNING.md`).

## Which robot, which runtime (2026-12-19)

- **Zenith autos run on the V2 robot, on Ivy.** `zenith.json`: robot `autos/robot-v2.json`,
  `deploy.commandLibrary` "ivy", `deploy.robotClass` `zenith/BioHorsV2ZenithRobot` (builds
  `BioHorsV2Robot`). Its verbs (`zenith/V2ZenithCommands`) are thin wrappers around the shared V2
  commands: `intakeOn` / `intakeOff` = `V2Commands.intakeCollect` / `intakeStop`, `spinUp` = the
  shooter at `AUTO_SHOOTER_RPM` until at speed, `score count` = `AutoVolley` with the turret on the up
  cell, `flowerBarDown` / `Stow` = `V2Commands.flowerBar`; `holdingPiece` / `hopperEmpty` read
  `TransferBallSensor`, `hopperFull` reads `IntakeCurrentSensor`. Path steps are `DriveLeg`s (done on
  `!follower.isBusy()`); a turn-in-place step is Zenith's own `TurnInPlace`. The turret aims at the kick-off cell in INIT and the shooter runs from PLAY.
  Read `commands/README.md` before changing it.
- `v2-one-tip` (+ `-blue`, written by `node tools/mirror_auto.mjs v2-one-tip`) is the V2 proof auto:
  OneTipV2Auto's start, preload volley and park leg. `V2ZenithAutoMatchTest` runs the deployed file
  as a physics match, RED and BLUE. It has no park reserve or stuck retry (OneTipV2Auto keeps those):
  a Zenith auto has none unless its steps say so.
- **The V1 routes are retired from deploy:** `autos/v1/two-tip(-blue).auto.json`, pinned to
  `autos/robot.json` (V1). Against V2 they fail `START_ILLEGAL` (the V2 back plate is 7.02 in behind
  the drive centre, V1's 7.8, so from the V1 start the robot is 0.79 in off the south wall). Their deployed copies in the assets, the assets' `robot.json`
  and the SolversLib runtime (`zenith/BioHorsZenithRobot`, `ZenithSubsystems`) stay for the V1 sim
  tests (`ZenithAutoMatchTest`, `StateMachineAutoMatchTest`; `AutoPosesTest` reads `autos/v1`
  itself); no OpMode runs them, and deploy no longer refreshes the copies. Still live, do not delete:
  `BioHorsCommands` (the verb names) and `ScoreCommand` (the volley timing every V2 auto's
  `AutoVolley` reads), and `PollenEstimate` (the V1 state-machine auto's `AutoMechanisms`).
- A new Zenith auto for this robot: plan against `robot-v2.json`, put it in `autos/`, mirror it for
  BLUE, `zenith validate`, `zenith deploy`, `zenith codegen <auto>`, and run it in a test like
  `V2ZenithAutoMatchTest`.

Everything below this section describes the **V1** robot (the headless-match section near the end
covers both, its last paragraph V1 only).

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
./gradlew :TeamCode:testDebugUnitTest --tests "*V2ZenithAutoMatchTest*"
npx zenith sim v2-one-tip --json     # zenith.json's sim command: only the named-auto test (finishes, trace)
```

V2 (what runs on the robot): `BioHorsV2Sim` (fake hardware and physics), `BiobuzzMatch` (pollen,
flowers, hive cells, tips, launch legality, contact, strafing), `SimV2ZenithAuto` (the deployed Ivy
auto with Zenith's trace) and `V2ZenithAutoMatchTest` (RED and BLUE, 30 s stop, launches, tips, park,
no contact, a timed-out leg holding where it gave up). For step 12, RED runs twice and the decoded
logs must match, and the follower's pose at the stop must agree with the sim's truth within 1 in. There
is no strafing check, and `v2-one-tip` would fail the skill's under-a-fifth rule: its park leg, copied
from `OneTipV2Auto`, is 98 % sideways by `zenith validate`'s STRAFE_FRACTION. Its checks are
for `v2-one-tip` only: a new V2 auto needs its own test like it (`zenith sim <auto>` only checks that
the named auto finishes and writes its trace). No turret-limit check either: the one-tip aims straight ahead;
`V2AutoMatchTest` checks the limit on the hand-written two-tip.

V1 (retired routes in `autos/v1`, SolversLib runtime, sim only): `BioHorsSim`, `TracedZenithAuto` and
`ZenithAutoMatchTest`. Its match tests (RED twice with identical logs, BLUE once, 30 s stop, AUTO-only
score) have been `@Disabled` since PR #95; only its Pinpoint-fault test runs
(`--tests "*.ZenithAutoMatchTest*"`). RLOGs and traces go to `TeamCode/build/sim/`.

The match's scoring is a RULE (from the cell's quarter, outboard, facing it within 15 deg). There is
also a physics mode (`BiobuzzMatch.usePhysics()`): real balls from the CAD shooter exit
(`ShotModel`) into a physics hive (`BiobuzzHive`) that tips under 8 and spills.
`theAutoWithRealBallsInPhysics` runs the auto that way and reports (it asserts accounting, not a
score: the shot is not measured yet). Under any plausible shot the current score spots are too close
to the cells; see `docs/TUNING.md` 9a before re-planning where the robot scores.
