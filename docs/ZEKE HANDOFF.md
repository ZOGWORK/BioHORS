# BioHORS handoff: everything an agent needs to change this robot's code

Written 2026-12-09 from `main` after #102, #103 and #105 (chained legs, fixed 18 deg hood, 2830 rpm, boot sounds). Read this first, then `AGENTS.md` (repo root), which holds the
hard rules for SimLoop sim tests. When the two disagree, the code is the truth: check it.

The team: HORS (ZOGWORK org), FTC season 2026-27, game **BIOBUZZ**. The robot is the **V2 robot**. Everything
named V1 (`BioHorsRobot`, `MainHorsTeleOp`, `TwoTipStateMachineAuto`, the V1 Zenith route in `autos/v1`) is the retired first robot,
kept only because its sim tests still use it. **Edit V2 code unless told otherwise.**

---

## 1. Ground rules (do not skip)

1. **Branch, PR, never push to `main`.** Repo `ZOGWORK/BioHORS`. Pass `--repo ZOGWORK/BioHORS` to `gh`.
2. **No Claude credit in git**: no `Co-Authored-By: Claude`, no "Generated with Claude Code" in PR bodies. Commit as
   the repo's git user.
3. **Review gate.** Loopy (`loopyreviews-bot`) reviews every PR. Fix each finding, reply on its thread, resolve the
   thread, comment `@loopyreviews-bot review` to re-run. Merge only when Loopy's summary comment says **5/5** and its
   "last reviewed `<sha>`" is the PR's current head. If Loopy says "could not finish" repeatedly, ask the user before
   using the **self-review fallback**: four fresh reviewers on the PR's diff (two checking `AGENTS.md` rules, two
   hunting bugs), every finding checked against the code and fixed, the full test suite run on the exact head commit,
   then merge with `gh pr merge --match-head-commit <sha>` only when that scores "SELF-REVIEW 5/5" (never call it
   Loopy's score). Go back to Loopy as the gate as soon as it reviews again.
4. **Run the tests after every change** (section 3). Say so plainly if you did not.
5. **Every number carries a provenance label** in a comment: `MEASURED`, `MEASURED FROM CAD`, `SET BY HAND`, `SPEC`,
   `NEEDS MEASUREMENT`, `CARRIED OVER`, `PLACEHOLDER`, `APPROX`, `SET FROM SIM`, `SET FROM EDITOR`,
   `CALIBRATED FROM SIM`, `CALIBRATED FROM ROBOT`. When you move a point because the user asked, label it
   `SET BY HAND (the team, <date>: "<what they said>")`. Never present a placeholder as measured.
6. **A new sim test must fail once on purpose** before you trust it (break the thing, see red, put it back).
7. AUTO is 30 s, hard cutoff. Auto shoots pollen only.
8. Do not touch the `MAINHORS26` repository.

---

## 2. Layout

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
  robot/       BioHorsV2Robot (V2: builds every subsystem from one HardwareMap)   BioHorsRobot (V1)
  subsystems/  V2Constants (EVERY V2 number and hardware name), TurretController, ShooterController,
               TransferController, IntakeController, GateController, FlowerBarController, IndicatorLights,
               IntakeCurrentSensor (hopper FULL from intake amps), TransferBallSensor (pollen aboard from the
               transfer encoder), DriveController, MechanismConstants (shooter PIDF gains, V1 numbers)
  auto/        TwoTipV2Auto (THE auto), V2AutoPoses (its points), V2ShootingZone (where it may fire),
               AutoPoses (V1 points + the RED->BLUE mirror helpers `of` / `heading`), V1 state-machine auto
  teleop/      V2TeleOp (THE teleop), VolleySequence (the Y volley), MainHorsTeleOp (V1)
  aim/         FieldTargets (hive cells), AimController (lead aim), Alliance, PoseHandoff (auto -> teleop pose),
               PoseSanity (bad-pose guard), FireGate, DistanceSpeedTable
  pedro/       Constants (Pinpoint localizer, drivetrain, MEASURED Foresight limits, createFollower), tuners
  opmodes/     ChooseAlliance (run before the auto), SystemsCheck (pit check), TurretMesh (gear meshing)
  tuning/      V2ShooterTuner ("V2 Shooter Tuner", core in tuning/shooter/), shooter tuners
  utilities/   RlogTelemetry (match log to /sdcard/FIRST/PsiKit/*.rlog), EndgameAlerts, LowBatteryWarning,
               PreMatchCheck, BootSounds (the team's start-up and Driver Station connect sounds, WAVs in
               TeamCode/src/main/res/raw; no OpMode plays a sound)
  zenith/      the Zenith autos on V2 (BioHorsV2ZenithRobot, V2ZenithCommands, generated/V2OneTip*), plus the
               retired V1 runtime for the V1 sim tests; ScoreCommand holds the volley timing both use
TeamCode/src/test/java/org/firstinspires/ftc/teamcode/
  sim/         BioHorsV2Sim (V2 fake hardware + physics), BiobuzzMatch / BiobuzzHive / BiobuzzPhysicsWorld
               (the game), V2AutoMatchTest, V2ZenithAutoMatchTest / SimV2ZenithAuto (the Zenith autos on V2),
               V2TeleOpSimTest, V2HoodSweepTest, SystemsCheckSimTest, V1 tests
  <package>/   unit tests next to what they test (auto/V2AutoPosesTest, subsystems/TurretControllerTest, ...)
docs/          TUNING.md, ROBOT_CAD.md, LIVE_DRIVE.md, team packet
advantagescope/Robot_BioHORS_V2   the 3D robot model for AdvantageScope (built from the CAD STEP)
.claude/skills/                    write-a-sim-test, debug-a-failing-sim, add-a-mechanism, review-sim-code, ...
```

Stack: FTC SDK 12.0.0 (do not downgrade: SimLoop needs it), PedroPathing 3.0.2 (`com.pedropathing:revhub:3.0.2`),
SimLoop `v0.2.0-alpha.2` (test only), Panels `@Configurable` (static fields tunable live from the dashboard).

---

## 3. Build and test

On Windows (Git Bash):

```bash
export JAVA_HOME="/c/Program Files/Android/Android Studio/jbr"
./gradlew.bat :TeamCode:testDebugUnitTest --continue                       # everything, a few minutes
./gradlew.bat :TeamCode:testDebugUnitTest --tests "*V2AutoMatchTest*"       # just the auto as a match
./gradlew.bat :TeamCode:testDebugUnitTest --tests "*V2AutoPosesTest*"       # the shooting spots
./gradlew.bat :TeamCode:assembleDebug                                       # the robot APK
```

In PowerShell use `.\gradlew.bat`. Reports: `TeamCode/build/reports/tests/testDebugUnitTest/index.html`. The expected
baseline is 0 failures. Three tests are `@Disabled` on purpose (the retired V1 autos: one in
`StateMachineAutoMatchTest`, two in `ZenithAutoMatchTest`); a few more report as skipped because they only run on
request (`assumeTrue`, e.g. `PocketAimTest`'s sweep).

Sim outputs (gitignored, under `TeamCode/build/sim/` or `build/sim/`): `v2-auto-<alliance>.trace.csv` (one line a
tick), `v2-auto-<alliance>-physics.rlog` (open in AdvantageScope with the `Robot_BioHORS_V2` model).

---

## 4. Frames and units (the usual source of silent bugs)

- **Field frame, everywhere in robot code** (aim, autos, sim): origin at field centre, **inches**, +X toward the
  audience's right (BLUE side), +Y away from the audience, heading **radians CCW from +X**. RED is x < 0.
  Facing north = `Math.PI / 2`, west = `Math.PI`, east = `0`, south = `-Math.PI / 2`.
- Field wall at |x|, |y| = 70.674 in. RED hive pivot x = -12.75 (BLUE +12.75); each hive has a NORTH (y > 0) and a
  SOUTH cell; one is "up". RED's south cell is up at kickoff; a tip swaps them.
- **BLUE is RED's point mirror**: (x, y, h) -> (-x, -y, h + pi). All auto points are written **for RED only**;
  `AutoPoses.of(alliance, pose)` and `AutoPoses.heading(alliance, h)` mirror them at run time. Never write BLUE poses.
- `DriveController` yaw input is positive **clockwise**; field headings are CCW.
- SimLoop's `plant` package uses a localizer frame 90 deg off the field frame; `AGENTS.md` rule 5 covers it. You only
  meet this inside `BioHorsV2Sim`.

---

## 5. The V2 robot

16.9 x 13.2 in frame (MEASURED FROM CAD); drive centre to front face 9.89 in, to back face 7.02 in, to each side
6.61 in. Mecanum, goBILDA Pinpoint odometry (pod offsets MEASURED by the Pedro tuner: x -4.683, y +0.589 in, Y pod
reversed, in `pedro/Constants`).

| Hardware name | What | Code |
|---|---|---|
| `frontLeft` `backLeft` `frontRight` `backRight` | drive (left side REVERSE) | `DriveController`, Pedro |
| `pinpoint` | odometry | `pedro/Constants`, `BioHorsV2Robot.pinpoint` |
| `intake` | intake motor, stages 1-2 | `IntakeController`, `IntakeCurrentSensor` (FULL from amps) |
| `transfer` | transfer motor | `TransferController`, `TransferBallSensor` |
| `shooter` | one flywheel, velocity PIDF, FORWARD (the team, 2026-12-11) | `ShooterController`, gains `MechanismConstants.V2_SHOOTER` (CALIBRATED FROM ROBOT) |
| `turretLeft` `turretRight` | two geared servos turning the turret, 1:1 overall, travel -190..+110 deg | `TurretController` |
| `gate` | one gate servo, open 0.7 / closed 0.0 | `GateController` |
| `flowerLeft` `flowerRight` | flower bar (stowed 1.0, down 0.1) | `FlowerBarController` |
| `light` | two goBILDA RGB lights daisy-chained on ONE servo port, same colour always (SET BY HAND, the team 2026-12-09) | `IndicatorLights` |
| `hood` | **no servo**: a FIXED hood at `HOOD_MIN_DEG` 18 deg from vertical (SET FROM SIM, NEEDS MEASUREMENT on the built part); `HOOD_ENABLED = false` | `BioHorsV2Robot.setHood` does nothing |

Hardware names must match the Robot Controller configuration **and** the fakes in `BioHorsV2Sim`. Change both or
neither.

Shooting: the turret aims at the alliance's up cell every loop, so the chassis never turns to shoot. A shot fires
when the gate opens with the flywheel at speed and the turret on target. Auto flywheel: `V2Constants.AUTO_SHOOTER_RPM`
= 3000 for the whole auto (SET BY HAND, the team 2026-12-12, on the robot; was 2830 SET FROM SIM; the V2 sim's grip `ShotModel.V2_GRIP_EFFICIENCY` is calibrated so 3000 gives the 210 in/s that scores from all three spots). The hopper holds 4 (`HOPPER_CAPACITY`).

---

## 6. The auto: `auto/TwoTipV2Auto` ("🐝 V2 Two Tip")

16 pollen, 2 tips, parked by about 28.0 s (sim, with the 2026-12-12 Foresight numbers). Alliance comes from the **Choose Alliance** OpMode (RED if never set).

### 6.1 How it is built

- **Points**: every pose and Bezier control point is a `public static final` in `auto/V2AutoPoses.java`, RED only.
- **One state machine**: `enum State` in `TwoTipV2Auto`. `enter(State)` starts the state's one action (a path, a bar
  move, a volley); `run()` decides each loop whether the state is finished; `next()` goes to the **next enum value
  in declaration order**. Some states jump instead (time checks, see 6.3).
- **Every leg is ONE Pedro path with ONE heading rule**: `.constant(h)`, `.heading(turn(from, to))` (one linear
  turn, the short way), `.heading(Interpolator.tangent)` or `Interpolator.tangent.reverse()` (drive backwards).
  Never stitch several heading pieces on one leg: that made V1's last leg twitch.
- `go(path, speedFraction)` follows one leg capped at that fraction of the MEASURED top speed (64.1 in/s, with the turret, 2026-12-12);
  `capped(path, f)` makes the capped path without following it.
- `followChain(leg1, leg2)` follows two capped legs as **one** Pedro path, with no stop between them. Two chains
  exist: `TO_GARDEN` runs straight on into the garden sweep, and `TURN_OUT` runs straight on up the lane to
  `SCORE_NORTH`. The first state of a chain ends when `follower.pathIndex() >= 1` (the follower is on the second
  leg), so the next state (`SWEEP_GARDEN`, `TO_NORTH`) starts nothing and just waits for the path to finish. Each
  leg must start where the previous one ends, heading the same way; `V2AutoMatchTest` checks there is no stop.
- `goSmooth(path, f)` (park leg only) also brakes early (`PARK_DECEL_CONSTRAINT` 30, SET FROM SIM) so the robot
  stops on the park spot instead of overshooting about 5 in and backing up.
- `curve(controls, end)` = Bezier from where the robot is, through the RED control points, to the RED end.
- `mechanisms()` runs every loop: turret aims at the up cell, and the intake **and the transfer run all auto** (the
  transfer at `TRANSFER_INTAKE_POWER` between volleys, pushing pollen against the closed gate; `feed()` while firing).
  Only the gate is firing-only: open for a volley, closed the rest of the time. Everything stops in `DONE`.
- A volley (`volley()`) waits until **all** of: path finished, robot inside `V2ShootingZone` for the up cell,
  flywheel at target, turret on target. Then it feeds for `4 x FEED_S_PER_PIECE + FEED_EXTRA_S` (ScoreCommand).
  If not ready within `VOLLEY_WAIT_S + SPINUP_TIMEOUT_S` it is skipped (counted in `volleysSkipped`).
- The auto tracks the hive: after 3 pollen into a cell with nectar, or 8 into an empty one, the hive tips and
  `upCell` switches. The order of volleys therefore decides which cell each one aims at. A **skipped** volley adds
  nothing and switches nothing, so every later volley shifts: after a skipped preload volley, `SHOOT_GARDEN` still
  aims at the south cell and `SHOOT_FLOWER` is no longer tip 2. The cells and tips in table 6.2 assume no volley was
  skipped.

### 6.2 The route, state by state (RED)

| State | Action (in `enter`) | Ends when | Points used |
|---|---|---|---|
| `SHOOT_PRELOADS` | volley 4 preloads, south cell (tip 1) | volley done | `START` = `SCORE_PRELOAD` (-13, -63.4, N) |
| `TO_GARDEN` | **chain**: curve off the wall turning N->W, then straight on into the sweep | follower on leg 2 | `TO_GARDEN` controls -> `GARDEN_SWEEP_START` |
| `SWEEP_GARDEN` | (leg 2 of the chain) west along the garden row, `SWEEP_SPEED`, a wall ride: aimed `GARDEN_WALL_PRESS_IN` 0.75 in into the south wall so the robot presses flat on it (the team, 2026-12-12) | path done, within `SWEEP_END_PROGRESS_IN` of the end in x, or `SWEEP_TIMEOUT_S` | -> `GARDEN_SWEEP_END` (-59, into the wall, W) |
| `TURN_OUT` | **chain**: curve out of the corner turning W->N, then straight on up the lane | follower on leg 2 | `TURN_OUT` controls -> `TURN_OUT_END` (-52, -50, N) |
| `TO_NORTH` | (leg 2 of the chain) curve up the lane, tangent heading | path done | `TO_NORTH` -> `SCORE_NORTH` (-24, 49, N) |
| `SHOOT_GARDEN` | volley 4 into the north cell (turret ~-165 deg) | volley done | `SCORE_NORTH` |
| `TO_FLOWER` | flower bar down, hold | `BAR_DROP_S` passed | (= `FLOWER_APPROACH`) |
| `COLLECT_FLOWER` | line in at `PICKUP_SPEED` | path done or `COLLECT_FLOWER_TIMEOUT_S` | -> `FLOWER_PICKUP` (-24, 58, N) |
| `WAIT_FLOWER` | sit | hopper full or `FLOWER_WAIT_S` | |
| `BACK_TO_NORTH` | line straight back, no turn | path done | -> `SCORE_NORTH` |
| `SHOOT_FLOWER` | volley 4 (tip 2) | volley done | `SCORE_NORTH` |
| `TO_WEST_FLOWER` | bar stowed, curve, turn N->W | path done | `TO_WEST_FLOWER` -> `WEST_FLOWER_APPROACH` (-46, -24, W) |
| `BAR_DOWN_WEST` | bar down, hold | `BAR_DROP_S` | |
| `COLLECT_WEST` | line in at `PICKUP_SPEED` | path done or timeout | -> `WEST_FLOWER_PICKUP` (-62.5, -24, W; 4.5 in deeper than V1's, the team 2026-12-12: presses until the bar meets the wall) |
| `WAIT_WEST` | sit | full or `FLOWER_WAIT_S` | |
| `TO_SOUTH_SPOT` | bar stowed, curve, **reversed** tangent | path done | `TO_SOUTH_SPOT` -> `SCORE_SOUTH` (-13, -62.4, N) |
| `SHOOT_WEST` | volley 4 into the south cell | volley done | `SCORE_SOUTH` |
| `TO_PARK` | bar stowed, curve, one turn to face east, early braking (`goSmooth`) | path done | `TO_PARK` -> `PARK` (-55.1, 34, E) |
| `DONE` | everything off, turret centred | | |

### 6.3 Time rules (all `public static double` in `TwoTipV2Auto`, SET FROM SIM)

- `LEAVE_FOR_WEST_FLOWER_BY_S` 19.0: after tip 2, go to flower 0 only if the clock is at or under this; else park.
- `SKIP_LAST_VOLLEY_AFTER_S` 26.0: leaving flower 1 after this skips the tip-2 volley and parks.
- `SKIP_WEST_VOLLEY_AFTER_S` 27.5: reaching the south spot after this skips the last volley **and the park**:
  `TO_SOUTH_SPOT` goes straight to `DONE`, so the robot ends at `SCORE_SOUTH`.
- `PARK_IF_BEFORE_S` 26.5: after the last volley, `TO_PARK` only if the clock is at or under this; else `DONE`
  where it stands.
- So table 6.2's straight sequence has early exits: `SHOOT_FLOWER` -> `TO_PARK` (late for flower 0),
  `WAIT_FLOWER` -> `TO_PARK` (late for tip 2), and `TO_SOUTH_SPOT` or `SHOOT_WEST` -> `DONE` (no time to park).
- Speeds: `DRIVE_SPEED` 1.0, `LANE_SPEED` 0.85, `SWEEP_SPEED` 0.35, `PICKUP_SPEED` 0.25. Waits: `FLOWER_WAIT_S`
  1.2, `COLLECT_FLOWER_TIMEOUT_S` 1.5, `VOLLEY_WAIT_S` 2.0 (PLACEHOLDER).

### 6.4 Recipes

**Move a point** ("move the north shooting spot 4 in west"):
1. Change the constant in `V2AutoPoses` (RED coordinates; BLUE follows). Update its label:
   `SET BY HAND (the team, <date>: "<request>")`.
2. If it is a shooting spot (`START`, `SCORE_NORTH`, `SCORE_SOUTH`), it must stay inside `V2ShootingZone`: own half
   with 3 in margin, outboard of the cell's outer face (|y| > 21.6), 40-58 in from the cell, and the cell within the
   turret's -190..+110 deg for that heading. `V2AutoPosesTest` checks this.
3. Points are shared: `FLOWER_APPROACH` **is** `SCORE_NORTH`, `SCORE_PRELOAD` **is** `START`, `SCORE_SOUTH` uses
   `START.x()`. Moving one moves the other; split them if that is not wanted.
4. Re-shape the neighbouring legs' Bezier control points if the curve now cuts a corner, the wall or the hive frame.
   The legs into and out of the point are the arrays named in table 6.2.
5. Run `V2AutoMatchTest` (and `V2AutoPosesTest`). It fails on: under 16 scored, not 2 tips, a state skipped or out of
   order, parking late or off the spot (2 in), not partly in the loading zone, any wall/field contact, gate opened or
   a shot launched outside a shooting zone, driving into a flower with the bar up, any miss, RED runs not identical,
   BLUE scoring differently. Read the failure message: it names the tick, the position and the state.

**Move an action** ("drop the bar earlier", "shoot from flower 1's spot instead"):
- What happens on arrival at a point is the `enter()` case of the state that arrives there; what ends it is the
  `run()` case. Move the call (e.g. `robot.flowerBar.setDown(true)`) between those cases.
- To make a volley happen somewhere else, the robot must be **stopped** (`!follower.isBusy()`) inside a shooting
  zone. A volley state placed after a path state is the pattern.

**Add, remove or reorder a step**:
- Add/remove/reorder entries in `enum State` (order = the default sequence), give each an `enter()` case and, if it
  does not end with "path done", a `run()` case. Fix every explicit `enter(State.X)` jump.
- `V2AutoMatchTest` builds its expected state sequence from `TwoTipV2Auto.State.values()` at run time, so a new,
  removed or reordered state is expected automatically: there is no hand-written list to edit. It does require every
  state to run, in order, so a state that only some runs reach breaks it. 16 scored and 2 tips are hard
  requirements of the test: change them only if the user changes the plan.
- Re-check timing: the run must finish (`DONE`) before 30 s; the test prints when each state started.

**Change a chained leg**: edit the leg inside the `followChain(...)` call in `enter()`. If you move the join point
(`GARDEN_SWEEP_START` or `TURN_OUT_END`), both legs move with it; keep the heading at the join the same on both
sides or the robot will twitch there. To break a chain back into two stops, give the second state its own `go(...)`
in `enter()` and end the first state on "path done" again.

**Change speed**: the `*_SPEED` fields. Faster legs can overshoot into walls in the sim; watch for contact failures.

---

## 7. The teleop: `teleop/V2TeleOp` ("🐝 V2 TeleOp")

The class Javadoc is the authoritative control list. Summary, gamepad1:

| Control | Action |
|---|---|
| Left stick / right stick X | drive, strafe / turn |
| (always) | turret tracks our hive's cell on our half; with the robot still it holds until the aim moves over 1 deg (`V2Constants.TURRET_HOLD_*`) |
| Right / left bumper | nudge turret aim 2 deg right / left per press, up to 20 deg; X hold clears |
| B | gate toggle only |
| Y | volley (`VolleySequence`): spin up, open gate, feed for the fire window; Y again cancels |
| A | flower bar down / stowed (drive capped while down) |
| Right trigger / left trigger (hold) | intake in / outtake (in MANUAL: left trigger = chassis auto-aim) |
| Dpad down | shooter off / on (also cancels a volley) |
| Dpad left / right | shooter full-speed rpm - / + |
| Dpad up, tap X | hood up / back down (**inactive**: hood disabled) |
| X (hold) | reset pose to the reset corner, clear nudge, centre turret for 0.9 s, blue for 5 s |
| X double-tap | MANUAL mode on / off (two presses within `DOUBLE_TAP_S` 0.4 s, either driver; never a reset) |

Gamepad2 mirrors V1's second driver (see the Javadoc). In INIT: A picks flower bar stow/down, dpad up/down tunes it.
Shooter idles at `SHOOTER_IDLE_RPM` 500 from PLAY and goes to full speed (`V2_SHOOTER.targetRpm` 3150 plus trims) with pollen aboard, on Y or in a volley (the team, 2026-12-12; `V2Constants.SHOOTER_ALWAYS_FULL` false; on, it holds full speed from PLAY). Dpad down turns it off. Guards: a PoseSanity fault
(a jump; OFF FIELD is not checked in V2, `POSE_CHECK_OFF_FIELD` false) turns the light red and blocks READY, but the turret still aims from the Pinpoint's pose (`TURRET_AIM_THROUGH_POSE_FAULT`); only with no usable pose does it hold; shooter fault, endgame, low battery and slow-loop cues; lights per `IndicatorLights`.
**MANUAL mode (the fail-safe, 2026-12-12):** a double-tap of X locks the turret forward (no tracking, nudge
or lead) and turns gamepad1's left trigger into V1's chassis auto-aim (`MainHorsTeleOp`'s hold-to-aim: the robot
turns to face our hive's cell with `AimController.yawCommand`, yaw first, the driver keeps the translation).
With a bad pose the trigger does nothing ("auto-aim off: bad pose") and the driver aims by hand. Outtake
stays on gamepad2's A. Two short rumbles going in, one long coming out, "MANUAL (turret locked forward)" on
the telemetry, no light colour. A second double-tap resumes turret tracking and the left trigger outtakes again.
Telemetry "Distance to cell" (and `Shot/distanceIn` in the log): floor distance from the turret pivot to the target cell's aim point, `TurretController.distanceToTargetIn`, for a distance -> rpm table.
Sim test: `V2TeleOpSimTest` (drives `V2TeleOp` with a `GamepadScript`).

---

## 8. Tuning values and where they live

- **Everything V2** is in `subsystems/V2Constants.java`, labelled. Many are `public static` (not final) so Panels can
  change them live; a live change is lost on restart, so copy the final value back into code.
- Shooter PIDF: `MechanismConstants.V2_SHOOTER` (CALIBRATED FROM ROBOT 2026-12-11: kP 0.010865, kI 0, kD 0.000602, 1889.1 ticks/s at 12 V; Photo 2 paste-ready block; kP 0.02 and kF 1.0 SET BY HAND, the team 2026-12-12 (the Panels-tuned 0.03 is above the autotune's Ku 0.0291 and rang in sim: watch for ringing), target 3150 rpm SET BY HAND, the team 2026-12-12), re-tune with "V2 AutoTune Shooter".
- Drive limits: `pedro/Constants` (`MAX_FORWARD_IN_PER_S` etc., MEASURED by the Pedro Foresight tuner).
- Volley timing: `zenith/ScoreCommand` (`FEED_S_PER_PIECE` 0.4, `FEED_EXTRA_S` 0.2, `SPINUP_TIMEOUT_S` 2.0, all
  PLACEHOLDER), shared by the V1 Zenith autos, the V2 auto and the V2 Zenith autos.
- Open measurements (PLACEHOLDER / NEEDS MEASUREMENT): ball ground speed (`BALL_GROUND_SPEED_IN_PER_S` = 0 turns
  shoot-on-the-move lead off), volley feed cadence, the sim's ball grip, turret gear teeth now MEASURED (the team, 2026-12-12: two 80 T servo gears drive one 20 T pinion; the 25 T helical is on the pinion's hex shaft).
  `docs/TUNING.md` has the procedures.

---

## 9. The sim, in one paragraph

`BioHorsV2Sim` registers fake devices under the real hardware names, a mecanum plant tuned to the MEASURED Pedro
limits, a fake Pinpoint, flywheel, turret and servo plants. `BiobuzzMatch` scores pollen, tips the hive, checks
shooting zones, contact with walls/field elements, and flower pickups (`BiobuzzPhysicsWorld` is the physics mode with
real balls). OpModes run unchanged through `OpModeRunner.forTeamClass(...).teamPackages("org.firstinspires.ftc.teamcode.",
SimClockLoader.PEDRO_PATHING)`, so `ElapsedTime` reads sim time. Data passes in through `OpMode.blackboard` (e.g.
alliance via `PoseHandoff`). Never read the wall clock on a simulated path. Rules for writing sim tests: `AGENTS.md`
and `.claude/skills/write-a-sim-test`.

---

## 10. Gotchas that have bitten before

- Pedro 3.0.2 has no `Follower.curveCompletion()`: no mid-path markers. Split the leg into two states, or chain two
  legs and switch state on `follower.pathIndex()` as `TO_GARDEN` / `TURN_OUT` do.
- A turn with the robot's back 0.25 in off a wall swings its corners into the wall: drive off the wall first, then
  turn (that is why `TO_GARDEN`'s first control point goes straight up).
- The shooting zone is checked at the **stopped** pose, so a spot near a zone edge can pass in a test and fail on the
  robot when the follower stops an inch off. Keep spots a few inches inside.
- There is no hood servo: the hood is fixed at 18 deg. `setHood` and the teleop's hood buttons do nothing. If you
  change `HOOD_MIN_DEG` or `AUTO_SHOOTER_RPM`, re-run `V2HoodSweepTest` and `V2AutoMatchTest` (physics).
- OnBotJava files left on the Control Hub break Sloth hot-reload ("Fatal class locating error"); delete them on the
  hub, reinstalling does not clear them.
- The V1 tests that are `@Disabled` stay disabled: V1 is retired.

---

## 11. Before you hand back

- [ ] Tests run on the final commit, result stated (counts, failures).
- [ ] Every changed number has a provenance label.
- [ ] RED only in `V2AutoPoses`; BLUE checked by the test, not hand-written.
- [ ] PR open, Loopy 5/5 on the current head, then merged (or the user told which step is left).
- [ ] Say what was **not** verified on the real robot.

## Update 2026-12-11

The team corrected the intended motor: shooter FORWARD, transfer FORWARD (unchanged). PR #109 reversing transfer was closed unmerged. Teleop lights are now steady purple when empty/not ready and steady green when READY, with no collecting/spin-up colours or shooting flashes in teleop or auto. Non-shooting fault, reset, endgame, and pre-match cues remain; see `docs/POLLEN_CALIBRATION.md`.

Light update 2026-12-11: all automatic blink patterns removed. Reset holds solid blue for 0.9 s; faults stay solid red; endgame/final warning hold yellow for 1.8 s. Normal purple/ready-green and manual Systems Check remain. See `docs/POLLEN_CALIBRATION.md`.

Light update 2026-12-12: four colours only. Green means ONLY "ready to shoot"; blue for 5 s after a hold-X reset, over red too; red on faults; purple otherwise, including INIT with the pre-match check passing. No white or yellow (the endgame is rumbles only). The auto is green only when a volley is ready to fire or firing, never for a full hopper. The turret's reset hold stays 0.9 s on its own timer (`V2TeleOp.RESET_TURRET_HOLD_S`).

## Loop audit 2026-12-12

See `docs/reports/2026-12-12-loop-responsiveness.md`. V2 shares cached battery voltage with its shooter and samples intake current at most 20 Hz. Live RLOG streaming is opt-in; console capture is disabled. Log cleanup is asynchronous with a bounded STOP/start wait; a stuck receiver disables future logs rather than blocking control. TeleOp and auto stop mechanisms in `finally`, before log cleanup. File logs contain `Loop/*` phase timings. Hardware disconnect root cause is not proven; the saved older run includes a 9.216 V dip.
