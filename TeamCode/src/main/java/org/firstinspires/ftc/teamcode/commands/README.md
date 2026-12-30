# commands: the V2 robot on Ivy

Ivy is Pedro Pathing's command library (`com.pedropathing.ivy:pedro:1.1.1`). This package is the
shared layer every V2 OpMode builds on: `CornerParkV2Auto`, `OneTipV2Auto`, `TwoTipV2Auto` and
`V2TeleOp` (its button actions, in `teleop/V2TeleOpCommands`) all run on it. Each was checked
against its old state-machine version in the sim: identical traces, scores, park times and poses.
The Zenith autos run on it too (`zenith/BioHorsV2ZenithRobot`: Zenith's Ivy runtime runs this loop,
its verbs in `zenith/V2ZenithCommands` wrap these commands); they had no state-machine version, and
`V2ZenithAutoMatchTest` checks them.

## The loop every OpMode follows

```java
public void runOpMode() {
    Scheduler.reset();                    // FIRST: the Scheduler is static and global
    BioHorsV2Robot robot = new BioHorsV2Robot(hardwareMap, telemetry);
    Follower follower = Constants.createFollower(hardwareMap, foresight);
    try {
        while (opModeInInit()) { ... }    // plain code (or schedule + Scheduler.execute() here too)
        if (isStopRequested()) return;
        Scheduler.schedule(...);          // at PLAY: start() runs NOW, inside schedule()
        while (opModeIsActive()) {
            follower.update();            // 1. read: the pose, isBusy()
            Scheduler.execute();          // 2. decide + command: every running command, once
            robot.updateMechanisms(false);// 3. the robot's own update (shooter loop, turret estimate,
                                          //    sensors); CornerParkV2Auto needs only updateServos()
            robot.lights.update(ready);   //    lights that read the shooter / turret, after the update
            telemetry / blackboard / RlogTelemetry
        }
    } finally {
        Scheduler.reset();
        robot.stop();                     // commands do not stop motors when they end
        V2Commands.handOffPose(alliance, follower);
    }
}
```

**A new auto does not write this loop.** Extend `auto/V2AutoBase`, which runs it with the guaranteed
park, and write two methods, `startPose()` and `routine()`, from its blocks (`step`, `inOrder`,
`together`, `when`, `drive`, `shoot`, `intakeOn`, ...). `auto/PracticeAuto` is the example to copy;
`docs/guides/Daniel-Robot-Guide.pdf` is the step-by-step guide.

## What there is

`V2Commands` (requirements are the subsystem objects; instant = finishes the loop it starts):

| Factory | Does | Finishes | Requires |
|---|---|---|---|
| `shooterOn(robot, rpm)` | target + on | instant | shooter |
| `shooterTrack(robot, rpmSupplier)` | on, target follows the supplier every loop | never | shooter |
| `shooterOff(robot)` | off | instant | shooter |
| `waitShooterAtSpeed(robot, timeoutS)` | waits for `isAtTarget` | at speed or timeout | nothing |
| `turretAim(robot, degSupplier)` / `turretForward(robot)` | turret angle every loop | never | turret |
| `waitTurretOnTarget(robot, timeoutS)` | waits for `isOnTarget` | on target or timeout | nothing |
| `gateOpen(robot)` / `gateClose(robot)` | the gate | instant | gate |
| `intakeCollect(robot)` | intake in, transfer at its intake power | instant | intake, transfer |
| `intakeFeed(robot)` | both at feed power | instant | intake, transfer |
| `intakeStop(robot)` | both stopped | instant | intake, transfer |
| `flowerBar(robot, down)` | bar down / stowed (does nothing with no bar) | instant | flower bar |
| `lights(robot, fault, ready)` | setFault + update every loop | never | lights |
| `teleopVolley(sequence, ready)` | wraps teleop's `VolleySequence` (Y); cancel = press again | sequence idle | nothing |
| `autoReadyToShoot(...)` | the autos' volley start condition (a BooleanSupplier) | | |
| `turretDegToCell`, `clampAutoTurret`, `secondsUntilParkReserve`, `handOffPose` | the autos' shared maths | | |

`AutoVolley(robot, ready, pieces, onFired)`: the autos' volley. Waits for `ready` (stacking pollen
against the shut gate), skips after `VOLLEY_WAIT_S + ScoreCommand.SPINUP_TIMEOUT_S`, else opens the
gate and feeds for `pieces x FEED_S_PER_PIECE + FEED_EXTRA_S` with the volley boost. Requires
shooter, gate, intake, transfer. `fired()`, `skipped()`, `firing()`, `lightReady()`.

`DriveLeg.follow(follower, pathSupplier)`: one Pedro leg. Done on `!follower.isBusy()` (or
`arriveWhen`), `timeoutS(...)`, `stuckAfter(...)`, `holdOnGiveUp()`; `outcome()` says which.
`retryUntilArrived(onRetry)` restarts it from where the robot is until it arrives (the park).
Requires the follower.

`V2Paths`: `capped`, `cappedBraking`, `turn`, `curve`, `parkLeg` (the autos' path helpers).

Tests: `sim/IvySimTimeTest` (Ivy on sim time, a fresh Scheduler per run) and `sim/IvyCommandsTest`
(AutoVolley fires for its window with the gate open only then; DriveLeg arrives, and gives up STUCK).

## Rules for changing a V2 OpMode

1. **Do not edit this package's behaviour.** If you need something new, add a factory; never change
   a number. Every number stays where it is (V2Constants, TwoTipV2Auto, VolleySequence,
   ScoreCommand) with its provenance label.
2. **Keep the existing tests' assertions.** Same OpMode names, state keys, blackboard keys,
   telemetry captions and `Auto/*` log keys.
3. **Use `DriveLeg`, not `PedroCommands.follow`.** Ivy's `follow` finishes on
   `follower.atParametricEnd()` (before the robot settles) and requires nothing; the V2 autos have
   always waited for `!follower.isBusy()`. A chained path (`Paths.path(a, b)`) is one `Path` in
   Pedro 3.0.2: follow it as one leg, with `arriveWhen(() -> follower.pathIndex() >= 1)` to move on
   at the join. `PedroCommands.hold(follower)` reads the pose when the command is BUILT, not when it
   runs: use `Commands.instant(() -> follower.hold(follower.pose()))`.
4. **Build paths from "here" inside a supplier** (`DriveLeg.follow(f, () -> ...follower.pose()...)`
   or `Commands.lazy`), never when the sequence is built at PLAY.
5. **Waits**: `Commands.waitMs` is on sim time under OpModeRunner (`IvySimTimeTest`). Waits that
   read a Panels field must read it live (`waitUntil(() -> t.seconds() >= FIELD)`).

## How Ivy 1.1.1 behaves (read from its bytecode, and seen in the sim tests)

- `Scheduler.schedule(c)` calls `c.start()` immediately; its first `execute()` is in the next
  `Scheduler.execute()`. `Scheduler.execute()` runs `execute()` THEN `done()` for each command, so a
  command finishes in the loop its condition first holds.
- Groups (`sequential`, `parallel`, `race`, `deadline`) check a child's `done()` BEFORE its
  `execute()`, and a sequential group starts the next child without executing it. So every instant
  command in a sequence costs one loop, and a `waitUntil` that already holds still takes one.
- An interrupted `sequential` calls `end(INTERRUPTED)` on EVERY child from the current one to the
  last, including children that never started. A child's `end` must be safe before its `start`
  (`AutoVolley` and `DriveLeg` are).
- Conflicts: a new command whose requirements are held by a command of equal priority interrupts it
  (`ConflictBehavior.OVERRIDE`, the default); higher priority blocks it (`BlockedBehavior.CANCEL`:
  dropped). A group's requirements are the union of its children's, held for the whole group.
- `requiring(...)` REPLACES the requirement set; it does not add.
- `Scheduler.schedule` does not check whether the command is already running: schedule a running
  command again and it runs twice. Use `isScheduled()` first.
- `Scheduler.reset()` drops everything WITHOUT calling `end()`.
- The Scheduler is static. Under `OpModeRunner.forTeamClass(...).teamPackages("org.firstinspires.ftc.teamcode.",
  SimClockLoader.PEDRO_PATHING)` each run has its own copy (`IvySimTimeTest` proves it); a plain JUnit
  test that calls Ivy directly shares one with every other such test, so reset it.
- Ivy commands are on the scheduler's thread only; nothing here is thread-safe.
- `Groups.race` keeps its children in a `HashMap`: their order is not deterministic, and it notices a
  finished child only on its own step (its parent a loop later). `OneTipV2Auto.firstToFinish(...)` is
  a deterministic, same-loop replacement.
- `Groups.deadline`'s `done()` is seen only the next loop.
- Do not call `Scheduler.schedule` from inside `Scheduler.execute()`: the interrupted command still
  runs that pass, and its requirement removal wipes the new command's. `TwoTipV2Auto` runs its
  guaranteed-park trigger before `Scheduler.execute()` for this reason.
- Things that run every loop and read each other in a fixed order (V2TeleOp's drive, turret aim,
  intake mix, lights) stay plain loop code; only button actions and timed sequences are commands.
