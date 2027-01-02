# AGENTS.md — this project uses SimLoop

Instructions for an AI coding agent working in this repository, in the `AGENTS.md` format.
Check how your tool loads project instructions and confirm that this file is included. The
`simloop-agents/pointers/` folder has files for tools and projects that need an explicit pointer.

Everything above the last heading is about **SimLoop**, the simulation library this project tests with,
and is the same in every project. The last section is about your robot and is yours to fill in.

---

## What SimLoop is, in four sentences

SimLoop runs this project's real robot code — the actual `Robot`, the actual subsystems, the actual
OpMode logic — against **fake hardware** inside a plain JVM unit test. No Control Hub, no Driver
Station, no Android emulator, no Robolectric. Time comes from a fake clock instead of the wall, so the
same test produces the same log every time. That log is a PsiKit RLOG: AdvantageScope opens it, and
SimLoop's `loop` package can score it without a human watching.

It is a **`testImplementation` dependency**. Nothing in it runs on a robot, and no robot code should
ever import it.

- Package root: `org.horizon36596.simloop`
- Coordinate: `com.github.Horizon-36596:simloop:v0.2.0-alpha.2` (JitPack; the version keeps its leading
  `v` because a JitPack version *is* the git tag)
- Documentation: <https://libraries.horizon36596.org/simloop/>
- Licence: BSD-3-Clause
- Status: alpha. The API may change between alpha versions, so the version stays pinned.
- Needs FTC SDK 12.0 in this project.

## Run the tests with

```
./gradlew :TeamCode:testDebugUnitTest
```

On Windows, in PowerShell or cmd, that is `.\gradlew.bat :TeamCode:testDebugUnitTest` — the
extensionless `gradlew` is the Unix script and will not execute there. Most FTC teams are on Windows, so
check which shell you are in before reporting that a command failed.

Seconds, not minutes, and no hardware. **Run it after every change.** If you changed something and did
not run it, say so rather than implying you did.

---

## Rules for you, the agent

These are the things that make SimLoop code wrong in ways that still compile and still pass. Read them
before writing a test, not after one fails.

### 1. Do not invent an API

The public surface is completely listed below. If the thing you want is not in it, it does not exist,
and the right move is to say so. **Before claiming SimLoop can do something, check
[what it does not do](https://libraries.horizon36596.org/simloop/limits/).** A photoreal camera image,
intake rollers that really grip, a shipped field, a command scheduler and controller tuning are all
deliberately out of scope. Game-piece physics, a camera with distortion and occlusion, synthetic frames (never for tuning colour
thresholds) and fitting the plant to a real log
do exist, each with stated limits. A plausible method name half-remembered from another library is the single most common way
this goes wrong.

Every class, method and field, with units and frame on every number:
<https://libraries.horizon36596.org/simloop/javadoc/>.

### 2. Log keys gain a prefix when you read them back

`Logger.recordOutput("Slide/heightInches", x)` is read back as **`"RealOutputs/Slide/heightInches"`**.

Querying the unprefixed key throws `MetricNotFoundException`. It does not return zero, and that is
deliberate — a silent zero would make a broken assertion pass.

### 3. The tick order is read, decide, command, then update the world

```java
sim.robot.periodic();          // 1. robot code, unchanged - the same call the OpMode loop makes
sim.advancePhysics(deltaTime); // 2. the world moves, and the encoders learn what happened
Logger.recordOutput(...);      // 3. record what you will assert on
```

Updating physics first delays every response by exactly one tick. That produces a test that is subtly,
consistently wrong and looks fine.

### 4. Time is always seconds, and never the wall clock

`deltaTime` is the scenario's fixed step; `0.02` is 50 Hz, the rate an FTC OpMode loop is written for.
Never call `System.currentTimeMillis()`, `System.nanoTime()`, or anything else that reads real time, on
a simulated path. The clock is `FakeTimer`. Determinism is the whole point of the library — a test that
reads the wall clock is not reproducible, and its log cannot be compared against another run.

### 5. There are two frames, ninety degrees apart, and both are deliberate

- `plant` integrates a drivetrain pose in the **localizer frame**: +x forward, +y left, CCW positive.
- `field` places game pieces and trigger volumes in the **field frame** (FTC-Cartesian): +X right,
  +Y forward.

Convert with `org.horizon36596.simloop.field.FieldFrameTransform` — `fieldXFromLocalizer`,
`fieldYFromLocalizer`, `fieldHeadingFromLocalizer`, and the three inverses. Rotation only, no
translation; heading *rates* are not rotated.

**Nothing calls it for you.** Passing a pose across unrotated returns a confident wrong answer instead
of throwing: the robot lands somewhere plausible, rotated ninety degrees, and the scenario looks like it
ran.

### 6. Units are the caller's choice for mechanisms, and fixed for the drivetrain

Mechanism position units are whatever you decide they are, and **nothing converts them** — if the config
is in inches, the assertions are in inches. Drivetrain pose is always inches and radians. Put the unit in
every name you write (`heightInches`, not `height`), because the name is the only place it is recorded.

### 7. Write assertions that can fail

This is the rule an agent breaks most often, because a passing test looks like success.

Do not assert on a bound the model already guarantees. If the plant clamps a slide to `[0, 24]` inches
every tick, then `assertTrue(height <= 24)` passes no matter what the controller does — it tests the
model, not the robot. Assert on what the code under test can actually get wrong: overshoot, settling
time, final error, whether it held position, whether it arrived at all.

Before you finish, ask of every assertion: **what change to the robot code would make this fail?** If
you cannot name one, the assertion is decoration. The way to prove it is to break the thing on purpose,
watch the test go red, and put it back.

### 8. `UNKNOWN` is a real verdict and is not a pass

A guardrail can return `UNKNOWN`, meaning it could not tell. Read `Scorer.Score.unknowns()` before
trusting a score. Treating `UNKNOWN` as success is how a run that never really happened gets reported as
a good one.

### 9. SimLoop never imports season code

Facts reach it only through the `config` interfaces. If you find yourself wanting SimLoop to know about
a specific subsystem, the answer is a config implementation on this side, not a change to the library.

---

## The whole public surface

Thirteen packages in the current source tree. Check this project's pinned dependency before using a
type below: distortion, occluders, tilted tags and synthetic frames were added in
`v0.2.0-alpha.2` and are absent from `v0.2.0-alpha.1`. Every feature, one line each:
<https://libraries.horizon36596.org/simloop/features/>.

| Package | Classes | What it is for |
|---|---|---|
| `fakehardware` | `FakeMotor`, `FakeServo`, `FakeCRServo`, `FakeExternalEncoder`, `FakeDigitalChannel`, `FakeAnalogInput`, `FakeVoltageSensor`, `FakeImu`, `FakeGoBildaPinpoint`, `FakeSparkFunOTOS`, `FakeLimelight3A`, `FakeTouchSensor`, `FakeDistanceSensor`, `FakeRevColorSensorV3`, `ColorCounts`, `SwitchPolarity`, `FakeI2cDeviceSynchSimple`, `FakeHardwareMap`, plus `FakeDevice` and `AbstractFakeDevice` | Fake SDK 12.0 devices. Ticks, volts, `[-1, 1]` power; millimetres and radians on the odometry seam. They behave like the real SDK classes, including the awkward parts. |
| `plant` | `Mechanism1DofPlant`, `MultiDofMechanismPlant`, `PositionalServoPlant`, `OneDofPlant`, `MecanumDrivePlant`, `MecanumPoseIntegrator` | The physics behind the motors and servos. First-order models: time constant, max speed, end stops, gravity fraction. Not rigid-body. |
| `config` | `SimRobotConfig`, `MechanismSimConfig`, `DrivetrainSimConfig`, `PositionalServoSimConfig`, `ContinuousRotationSimConfig` | The interfaces this project implements to describe its own robot. The only way facts get in. |
| `sim` | `FakeTimer`, `ScenarioRunner`, `RlogDecodedCompare`, `SimElapsedTime` | Running a scenario and writing the log. `SimElapsedTime` is an SDK `ElapsedTime` on sim time. |
| `sim.live` | `GamepadInputSource`, `GamepadInputGate`, `GamepadInputTrack`, `GamepadState`, `KeyboardGamepadSource`, `RecordingGamepadInputSource`, `RealTimePacer` | Keyboard driving, recorded gamepad tracks, replay to the same log. The keyboard window is an unpublished module. |
| `opmode` | `OpModeRunner`, `OpModeRunResult`, `GamepadScript`, `OpModePhase`, `RecordingTelemetry`, `OpModeException` | Running this project's `OpMode` or `LinearOpMode` unchanged through INIT, the loop and STOP. |
| `simclock` | `SimClockLoader`, `SimClockElapsedTime`, `SimClockHooks`, `SimClockScheduler`, `JvmInstructions` | Used by `OpModeRunner.forTeamClass(...)` to move this project's own timer calls onto sim time. Not called directly. |
| `field` | `GamePiece`, `GamePieceTracker`, `PossessionState`, `TriggerVolume`, `FieldFrameTransform`, `FieldWorld`, `GamePiecePhysicsConfig`, `ObstacleBox`, `ScoringVolume`, `KinematicBody`, `HingeDynamics`, `BodyCell`, `ConvexShape`, `RobotShape`, `OrientedBox`, `StaticRobot`, `FootprintContact`, `RobotContact`, `SeededRandom` | Game pieces with possession and physics, goals, field structures, robot contact. Intaking is still a box test. |
| `sensor` | `SensorMount`, `RangeFinder`, `RangeHit`, `ColorProbe`, `ContactSwitch` | What a touch, distance or colour sensor on the robot sees or touches on the field. |
| `vision` | `CameraLens`, `CameraMount`, `CameraOccluders`, `SimCamera`, `CameraSighting`, `AprilTagLayout`, `SimTagCamera`, `TagSighting`, `SimFrameRenderer`, `SimFrame`, `FrameStyle`, `RigidTransform3`, `RobotFramePoint` | Which pieces and AprilTags a camera sees, and where, through a distorted lens with occlusion. Synthetic RGB frames for running a pixel pipeline; flat colours, never for tuning thresholds. |
| `fit` | `FirstOrderFit`, `GapReport`, `LeastSquares`, `RlogTimeSeries` | Fitting the first-order plant to a real robot log, and a sim-against-robot gap report. Changes no constant. |
| `loop` | `RunResult`, `Objective`, `Guardrail`, `EnvelopeGuardrails`, `Scorer`, `Gate`, `Milestone`, `LoopDriver`, `StopReport` | Reading a log back and scoring it. |
| `viz` | `MechanismSketch`, `MechanismSketchDefinition`, `JointDefinition`, `RevoluteJointDefinition`, `LinearJointDefinition`, `TurretSketch`, `TurretSketchDefinition`, `ArticulatedRobotModel`, `ShotArc`, `ShotArcRecorder`, `RobotVector3` | Drawing mechanisms, robot parts and shots for AdvantageScope. Inches and radians in, metres in the log. |

## The shape of every test

```java
FakeTimer timer = new FakeTimer();
ExampleRobotSim sim = new ExampleRobotSim();
Path rlogPath = Paths.get("build", "sim", "my-scenario.rlog");

sim.robot.slide.setLevel(ExampleSlide.Level.SCORE);

ScenarioRunner.run("MyScenario", ExampleRobotSim.ROBOT_CONFIG, timer, 150, 0.02, rlogPath,
        deltaTime -> {
            sim.robot.periodic();
            sim.advancePhysics(deltaTime);
            Logger.recordOutput("Slide/heightInches", sim.robot.slide.getPositionInches());
        });

RunResult run = RunResult.fromRlog("MyScenario", rlogPath, 150);
assertEquals(ExampleSlide.Level.SCORE.heightInches(), run.finalValue("RealOutputs/Slide/heightInches"), 0.5);
```

Logs go under `build/`, which is gitignored — that is where a run belongs. Open one in AdvantageScope by
dragging the `.rlog` file in.

Assert by reading the log back, not by reaching into the subsystem. A log-based assertion also works
against a run recorded on the real field, which is the point.

---

## When you are stuck

In this order, stopping as soon as one answers it:

1. <https://libraries.horizon36596.org/simloop/limits/> — is this out of scope on purpose?
2. <https://libraries.horizon36596.org/simloop/troubleshooting/> — failures that read like a robot-code
   bug and are not.
3. <https://libraries.horizon36596.org/simloop/llms/> — a flat index of every page, written for you.
4. <https://libraries.horizon36596.org/simloop/javadoc/> — the exact signature.

If none of them answer it, **say you do not know**. Guessing an API and writing a test that passes for
the wrong reason costs the team more than a plain stop does.

---

## About this project

<!-- Everything above is about SimLoop and is the same in every project.
     Everything below is yours. Fill it in - an agent that knows your subsystems and your units writes
     far better code than one that has to guess them. -->

- **Team:** HORS (ZOGWORK org). FTC team number: not filled in yet. Season: 2026-27 BIOBUZZ.
- **Stack:** FTC SDK 12.0.0, PedroPathing Quickstart v3.0.2 (`com.pedropathing:revhub:3.0.2`,
  `tuning:1.0.3`), SimLoop `v0.2.0-alpha.2`. Do not downgrade the SDK: SimLoop needs 12.0.
- **Robot code lives in:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`
  (`subsystems/`, `teleop/`, `auto/`, `pedro/`).
- **Robot:** mecanum drive with goBILDA Pinpoint odometry (2 pods, 4-bar). Two intake motors run
  together. Two INDEPENDENT shooters, pollen and nectar: one goBILDA 5000-series 6000 RPM motor each,
  both spinning the same physical direction, at different speeds. Two independent gate servos, one per
  shooter. No turret: aiming turns the whole chassis. A Logitech webcam exists but v1 code uses no camera.
- **V2 robot (2026-11-28, replacing the one above):** ONE pollen shooter (`shooter`) on a turret
  turned by ONE geared Axon MAX MK2 servo (config name `turretServo`, `turretLeft` until 2026-12-28; an Axon since 2026-12-26, before that two goBILDA torque servos; 315 deg of travel on a 600-2400 us pulse, `V2Constants.SERVO_RANGE_DEG`, SPEC rate, NEEDS MEASUREMENT with Servo Range Test; never the full 500-2500 us: at 2500 us it spun without stopping on the bench, the team 2026-12-27; forward is the servo's middle, limits +-155; `TURRET_DIRECTION` FORWARD since 2026-12-31, the Axon turns the other way from the goBILDA servos; not run on the turret yet; 80 T gear -> 20 T pinion, MEASURED by the team 2026-12-12,
  25 T helical -> 100 T ring, so 1:1), an intake motor (`intake`, stages 1-2) and a transfer motor
  (`transfer`, the rest), ONE gate (`gate`), and two daisy-chained goBILDA RGB indicator lights (one servo port named `light`: green means ONLY ready to shoot (the team, 2026-12-12): teleop's READY with FOUR pollen aboard (the team, 2026-12-14: "green at 4 only", from `IntakeCurrentSensor`), and in the auto a volley ready to fire or firing; an aimed teleop volley that fires at speed goes green, purple, green... until it ends (the team, 2026-12-31, `V2Constants.LIGHT_SHOT_BLINK_STEP_S` 0.15 s PLACEHOLDER); purple otherwise, also in INIT when the pre-match check passes; blue for 5 s after a hold-X reset (`V2Constants.LIGHT_RESET_HOLD_S`), over red too; red on faults; and the last 10 s of teleop blink purple / yellow, 1 s each, over everything else, the park cue (the team, 2026-12-13, `V2Constants.LIGHT_PARK_BLINK_S`); no white; the endgame's start is rumbles only; brightness cannot be set (the PWM signal only picks the colour); the turret's reset hold is its own 0.9 s (`V2TeleOp.RESET_TURRET_HOLD_S`);  READY still rumbles both gamepads). No OpMode plays a sound; `utilities/BootSounds` (`@OnCreate`) only swaps the SDK's own start-up and Driver Station connect sounds for `res/raw/biohors_startup.wav` and `biohors_connect.wav`.
  No nectar shooter. Code: `robot/BioHorsV2Robot`, `subsystems/V2Constants`,
  `TurretController`, `TransferController`, `IndicatorLights`, `IntakeCurrentSensor` (FULL from the intake's current, sampled at most 20 Hz), `TransferBallSensor` (ANY pollen from the transfer's encoder: the shooter idles at 2000 rpm in teleop (`V2Constants.SHOOTER_IDLE_RPM`, the team 2026-12-31; 500 before) and goes to full speed with pollen aboard, on Y or in a volley (`V2Constants.SHOOTER_ALWAYS_FULL` false, the team 2026-12-12; on, it holds full speed from PLAY); dpad down turns it off; the PLAY check that ran the intake and transfer for 1 s is OFF, `V2Constants.BALL_PROBE_AT_PLAY` false since 2026-12-08, so pollen is found only when a driver runs the intake; tests turn it on through `ConfiguredV2TeleOp.PROBE_AT_PLAY`),
  `teleop/V2TeleOp` (V1's utilities on V2: double-tap X = MANUAL mode, the fail-safe: turret locked forward and gamepad1's left trigger = V1's chassis auto-aim instead of outtake, nothing on a bad pose, double-tap again to leave (`V2TeleOp.DOUBLE_TAP_S`); B = gate toggle only (the intake and transfer stay on the triggers), dpad down = shooter off / on, dpad up = hood a step higher and a tap of X = hood back down (`V2Constants.HOOD_TELEOP_STEP`), A = flower bar, gamepad2 as V1's second driver (its bumpers nudge the turret, X held resets and X double-tapped toggles MANUAL, like gamepad1's; its A no longer outtakes, the team 2026-12-20), gamepad1's left trigger outtakes only once held 1.5 s (`V2TeleOp.OUTTAKE_DELAY_S`, the team 2026-12-31), PoseSanity and the Pinpoint status in words, shooter-fault guard, endgame / low battery / slow loop cues, the V2 pre-match check, a short driver screen (the team, 2026-12-17: "very crowded": Shot, Pollen, Shooter, Distance, Turret, and only the problems; gamepad1 back shows the calibration details; rebuilt every `V2TeleOp.TELEMETRY_PERIOD_S` 0.1 s, not every loop), a "Distance" line (turret pivot to the target cell's aim point, inches; logged as `Shot/distanceIn`, for the team's distance -> rpm table); shooting on the move: the turret leads against the robot's velocity by the ball's flight time, V1's `AimController.leadAimPoint`, off until `V2Constants.BALL_GROUND_SPEED_IN_PER_S` is measured), `tuning/V2ShooterTuner` ("V2 Shooter Tuner", the team 2026-12-12: replaces the relay autotune (FtcAutoTune, `tuning/autotune`, now deleted with its dependency; V1's Pollen/Nectar AutoTune OpModes went with it, V1 hardware being gone). An interactive TeleOp on gamepad1: PLAY starts the full tune of every speed by itself (the team 2026-12-12), with progress and an ETA on screen; A = run it again, X hold / Y shot / dpad pick a speed / bumpers + dpad left-right edit a setting / B stop or abort / back print. The core is `tuning/shooter/FlywheelTunerCore` (settings `TunerSettings`, maths `FlywheelMetrics`): UNDER 2 MINUTES since 2026-12-28 (the team: "I'm not going to run it for more than 4 minutes max"; `TunerSettings.MAX_TUNE_S` 118 ends it whatever happens; 46-66 s in sim): feedforward sweep -> kP / kD / kI per speed at 3120 and 500 rpm only (the shooting speed and the idle; each trial is one short power cut at speed, about 2 s; the highest kP that holds steady; scored on the hub's own velocity from 1000 up, as position reads land a few ms off on the robot) -> the bang-bang band -> a gain schedule -> verified (PASS/FAIL table; a miss backs off and tries again) -> a paste-ready block, applied live only on PASS; the filters are not tuned; battery >= 11.5 V; it drives both motors when `SHOOTER_TWO_MOTORS` is on and says on screen which it is tuning; **bang-bang** (the team, 2026-12-28): `ShooterController.Config.bangBangRpm`, full power while more than that far under the target and none that far over, the PIDF inside, only for targets of 1000 rpm up; `V2_SHOOTER` 100 SET FROM SIM, 0 = off, V1's shooters off; `Tuner/*` in the log; `V2ShooterTunerSimTest` runs it in sim on the hub-like encoder (`sim/HubVelocityFakeMotor`) and it passes every speed there with the robot's read jitter (`setPositionReadJitterS`). Before it, `V2_SHOOTER` was CALIBRATED FROM ROBOT 2026-12-11 (Photo 2 paste-ready block): kP 0.010865, kI 0, kD 0.000602, kF 1.0 at 1889.1 ticks/s; since 2026-12-31, with two motors, kF 0.70 and kS 0.06 (CALIBRATED FROM ROBOT, that day's logs), kP 0.003 and kD 0.0002 (SET BY HAND in Panels, the team; at 0.01 the wheel swung while waiting), idle kP 0.002, and no volley boost in teleop (it made the later pollen leave about 200 rpm faster; the autos keep it, `V2Constants.AUTO_BOOST_RPM_PER_SHOT`); before that kP 0.02 and kF 1.0 SET BY HAND (the team, 2026-12-12; the Panels-tuned 0.03 is above the autotune's Ku 0.0291 and rang in sim; NEEDS CHECKING for ringing) and target 3120 rpm SET BY HAND (the team, 2026-12-13, in Panels: "my new perfect"; the volley boost 68 rpm a pollen every 0.4 s up to 220 (raised from 65 / 200 in Panels 2026-12-13 for the last pollen), and the teleop volley feeds the intake at 0.9 and the transfer at 0.8, then both at full power from 1.1 s for the last pollen (`VolleySequence.LAST_BALL_*`), 2.6 s in all (the team, 2026-12-31; 0.65 grouped well but felt too slow, 1.0 / 0.9 pulled the wheel to 2640 rpm and the last two balls missed), `V2Constants.INTAKE_FEED_POWER` / `TRANSFER_FEED_POWER` / `VolleySequence.FIRE_WINDOW_S`; the autos keep 0.95 for 1.8 s (`V2Constants.AUTO_FEED_POWER`); the gate opens to 0.72, `GATE_OPEN`); V1 keeps `POLLEN_SHOOTER`; no shooter is ever driven backwards: above target it coasts (`ShooterController.Config.allowReverse` false, SET BY HAND 2026-12-12: the V2 shooter motor ran very hot, its log showed reverse power); V2's feedback gains are scheduled by target rpm (`V2_SHOOTER.gainSchedule*`: kP 0.002, kD 0 at the 500 idle, SET FROM SIM; the plain gains from 2500 rpm up), because the hub's velocity moves in ~43 rpm steps (28-tick encoder) and full-speed gains made the idle jitter; the derivative acts on the measured speed (no kick on a target change); `sim/HubVelocityFakeMotor` gives a sim motor the hub's stepped velocity; `V2Constants.SHOOTER_DIRECTION` is FORWARD, MEASURED (the team, 2026-12-12: launches correctly on the robot; transfer stays FORWARD); the V2 sim flywheel tops out at the same 1889.1), bumpers nudge the turret 2 deg a press up to 20 deg, also with no usable pose (from the held aim); on a PoseSanity fault (OFF FIELD, a jump) the turret still aims from the Pinpoint's pose (`V2Constants.TURRET_AIM_THROUGH_POSE_FAULT`, the team 2026-12-12; red light and no READY as before); V2 TeleOp does not check OFF FIELD at all (`V2Constants.POSE_CHECK_OFF_FIELD` false, the team 2026-12-12: they practise without a walled field), only POSE JUMPED and an unusable Pinpoint, and the turret aims at the cell every loop (the still-robot hold, `TURRET_HOLD_*`, was removed 2026-12-20: the team saw more drift with it), **Ivy** (Pedro Pathing's command library, `com.pedropathing.ivy:pedro:1.1.1`, 2026-12-14): every V2 OpMode runs on it, the shared commands in `commands/` (`V2Commands`, `AutoVolley`, `DriveLeg`, `V2Paths`; read `commands/README.md` before changing a V2 OpMode: the loop order, `Scheduler.reset()` first, and Ivy's traps), teleop's button actions in `teleop/V2TeleOpCommands`, and the rest of its loop in parts it calls in a fixed order (`TurretAim`, `DriverCues` (rumbles and lights), `DriverScreen`, `TeleopLog`, sharing one `TeleopFrame` a loop; button and state edges by `utilities/Edge`; split 2026-12-19 with no change in behaviour, checked once by a temporary byte-for-byte trace of every device, rumble and screen that is not in the repo; the only difference, invisible in sim, is that the cues read the match clock once a loop instead of three times); `IvySimTimeTest` / `IvyCommandsTest` prove Ivy runs on sim time with a fresh scheduler per run; V1 stays as it was; zenith/ now runs the Zenith autos on V2 on Ivy too (`zenith/BioHorsV2ZenithRobot`). `opmodes/TurretMesh` (INIT holds the turret forward to mesh the gears; the dpad walks it to each limit), `opmodes/ServoRangeTest` (bench check of ONE servo's real travel: X / B in INIT pick it, the dpad steps it 0 / 0.25 / 0.5 / 0.75 / 1, A switches the pulse range 500-2500 <-> 600-2400 us and the hub's range is read back; added 2026-12-13 because the turret reaches only about 180 deg on the robot against the 300 deg spec; `ServoRangeTestSimTest`), `opmodes/HoodSweep` ("🐝 Hood Sweep", the team 2026-12-29: hood gear OFF; PLAY turns only the hood servo 0 to 1 over 12 s, then back to 0.5 (`HoodSweep.MESH_POS`) and holds it to mesh the hood; after that run nothing until `HOOD_POS_AT_25` is 0.5 too; A again, B pause; `HoodSweepSimTest`), `teleop/ReelHoopTeleOp` ("Reel Hoop Teleop", the team 2026-12-20, for filming a reel: shooter from 2500 rpm at PLAY, dpad +-10 / bumpers +-100, hold Y = gate open + feed, B = gate toggle, right trigger = intake, turret locked forward, lights cycle yellow / green / purple while the gate is open; `ReelHoopTeleOpSimTest`), `opmodes/SystemsCheck` (pit check after PLAY: intake, transfer and shooter encoders checked, gate, turret, flower bar and lights to watch; `SystemsCheckSimTest`). **Match log:** `utilities/RlogTelemetry` (PsiKit `core`, the same version SimLoop uses, now an `implementation` dependency) records every loop of `V2TeleOp`, `TwoTipV2Auto` and the V2 Zenith autos (`zenith/BioHorsV2ZenithRobot`) (shooter target/measured/power, turret, pose and velocity, intake amps, transfer, gate, lights, battery, loop time, the 3D model's parts) to `/sdcard/FIRST/PsiKit/*.rlog` and live on port 5800 (`LIVE_SERVER`; OFF by default, opt-in for practice only) for SolversScope or AdvantageScope. Off the robot it stays off (no `/sdcard/FIRST`). The V2 model's joints live in `RlogTelemetry.v2Components`, which `BioHorsV2Sim.robotComponents` calls. V2 keeps V1's flower bar (`flowerLeft`, `flowerRight`, V2's own positions on a wide 500-2500 us pulse: `V2Constants.FLOWER_BAR_STOWED` 1.0 (all the way back, also the INIT spot) and `FLOWER_BAR_DOWN` 0.22 (SET BY HAND, the team 2026-12-29: 0.16 was too low; a Panels edit moves the bar within a loop, `FlowerBarController.update()`); in `V2TeleOp`'s INIT, A picks stow or down and dpad up / down tunes it. TEMPORARY: `V2Constants.GATE_TOGGLE_IGNORES_SHOOTER_FAULT` lets B open the gate with the shooter unplugged) and adds
  an optional hood servo (`hoodServo`, the robot's own name for it; `V2Constants.HOOD_MIN_DEG` SET FROM SIM, the other `HOOD_*` PLACEHOLDER), now OFF: the servo was removed (2026-12-08) and the hood is FIXED at 18 deg from vertical (`V2Constants.HOOD_MIN_DEG`, chosen from 16-19 in sim 2026-12-09), `V2Constants.HOOD_ENABLED` false, so the robot never looks it up and dpad up / an X tap leave it alone (tests turn it on through `ConfiguredV2TeleOp.HOOD_ENABLED`).
  Geometry MEASURED FROM CAD ("Main Brobot.step", 2026-12-03): frame 16.9 x 13.2 in, front 9.89 /
  back 7.02 in from the drive centre, turret pivot 0.21 in behind it, Pinpoint pods MEASURED by the Pedro Pinpoint Tuner
  (2026-12-06): xPodOffset -4.683, yPodOffset +0.589 in, Y pod REVERSED (`pedro/Constants`; the CAD had guessed the pods the other way round).
  **Adjustable hood** ("Main Zeke V3.step", 2026-12-24; on the robot since 2026-12-29): `aim/ShotTable` maps distance to hood angle (15 to 25 deg back from vertical) and rpm, SET FROM SIM (`ShotTableTest`), one correction `ShotTable.RPM_SCALE` (0.968, CALIBRATED FROM ROBOT, 2026-12-31: 3150 rpm in MANUAL, the sim fitted to the team's called volleys in `docs/data/robot-volleys.csv`, `RobotVolleysTest`; 1.04 went far too high; that day's logs: the two motors hold speed at about kF 0.76, so 1.0 is not too low); ON, `V2Constants.SHOT_TABLE_ENABLED` true since 2026-12-29: V2TeleOp sets both every loop (so Panels' `targetRpm` does nothing in teleop; `shotTableSpeedScale` does) and the autos hold `HOOD_AUTO_DEG`. The hood does NOT move with the distance now: both `HOOD_POS_AT_25` and `HOOD_POS_AT_15` are 0 (SET BY HAND, the team, on the robot since 2026-12-30), its real angle not measured, so the shot table's speeds and the autos (`HOOD_AUTO_DEG`) are not checked for it; the sims that score use `sim/DesignedHood` (0.5, down to 0.467 closer in: a lower number lifts it). To get the distance back, re-mesh with Hood Sweep, which holds 0.5 (`docs/TUNING.md` 8c). `ShotTableTest.mapIsWritten` (`-Dsim.sweeps=true`) writes the table over the whole half to `build/sim/shot-map.csv`. The sim's version is `BioHorsV2Sim.adjustableHood`; 3D model `advantagescope/Robot_BioHORS_V3`. The wheel turns the other way from the old shooter's and has TWO motors, 1:1 (the team, 2026-12-24): `shooter2` copies `shooter` (`subsystems/SecondShooterMotor`), ON since 2026-12-28 (the team: it is on the robot; `V2Constants.SHOOTER_TWO_MOTORS` true, so the configuration must have it; NOT retuned for two yet), and is cut if the two fight.
  **Teleops** (the team, 2026-12-24): `teleop/V2TeleOp` is "🐝 Comp TeleOp" (the main one, drive motors on BRAKE; it was "🐝 V2 TeleOp"); `teleop/V3TestingTeleOp` ("🐝 V3 Testing TeleOp") is the same for practice, easier on the battery: drive on FLOAT (its cap, `PRACTICE_DRIVE_SCALE`, is 1.0, no cap, since 2026-12-29), the shooter idling until Y or B's open gate, and (the team, 2026-12-29) its left trigger outtakes at once and B toggles the gate, and (the team, 2026-12-31) its shooter speed follows the distance in MANUAL too, by a table for a hood that does not move (`ShotTable.FIXED_HOOD_RPM`, SET FROM SIM; a Regression line on the screen; `V3RegressionSimTest`); the Comp TeleOp keeps the 1.5 s hold and has no B toggle. Both run the transfer at full power the whole time they collect. The transfer saver (`subsystems/PollenStack`: 20 % with 2 pollen aboard, off with 3, thresholds CALIBRATED FROM ROBOT on the old build, 2026-12-12) is OFF, `V2Constants.TRANSFER_SAVER_ENABLED` false, since 2026-12-29: the team saw the transfer shut off on the robot (tests turn it on through `ConfiguredV2TeleOp.TRANSFER_SAVER`).
  **MANUAL's auto-aim finishes its turn** (2026-12-31, PLACEHOLDER gains, never run on a robot): `AimController.finishTurnCommand` brakes before the target, goes on to 0.7 deg and pushes harder while friction holds the robot short; the old `yawCommand` (V1's) stopped 2 to 3 deg off (`AimFinishTest`).
  **Y needs the hive** (the team, 2026-12-31; never run on a robot): in every V2 teleop Y does not shoot with the shooter more than 60 deg off the hive (`V2Constants.Y_FACING_AWAY_DEG`; four rumbles, NO SHOT on the screen; B's gate is not checked); in MANUAL with the left trigger held the volley waits for the auto-aim (3 deg, `Y_AIMED_DEG`, 2 s at most). With the position lost it shoots. Off: `yNeedsHive` on Panels' Switches page (`YNeedsHiveSimTest`).
  **Aim from the side** (the team, 2026-12-31; never run on a robot): the turret and MANUAL's chassis auto-aim point at `FieldTargets.shotAimPoint`, 6 in from the cell's middle toward its opening (`AIM_TOWARD_OPENING_IN`, SET FROM SIM, live on Panels' Switches page, 0 = the middle), so a shot from the side clears the near wall and lands toward the far corner; distances stay to the middle, and the autos still aim there (`ShotTableTest`).
  `teleop/RegressionTeleOp` ("🐝 Regression TeleOp", the team 2026-12-31; never run on a robot) is the Comp TeleOp for finding `aim/ShotTable`'s points by hand: starts in MANUAL, gamepad1's dpad left / right = 20 rpm, its bumpers = the hood servo by 0.005 (within 0.05 of `HOOD_POS_AT_25`), dpad up saves distance, rpm and hood (screen, and `Shot/points` in the log); the left trigger is the Comp TeleOp's (`RegressionTeleOpSimTest`).
  `teleop/CameraTeleOp` ("🐝 Camera TeleOp", the team 2026-12-25; never run on a robot) is the Comp TeleOp with the hive camera always on
  (`V2TeleOp.cameraAim()`): `vision/HiveLocalizer` turns `HiveVision`'s checked sightings into a full pose correction, heading included (a small difference is taken as the turret's
  mesh, a trim; a big one as the heading's), so hold-X is optional (B, or the touchpad, either pad, localizes afresh from the camera; again cancels; three short rumbles: no camera, or MANUAL; B never moves the gate in it): not localized, or the Pinpoint dead and nothing seen, the turret sweeps for a hive
  (`HIVE_SEARCH_*`); a Pinpoint pose jump is cleared by the camera (not for MANUAL); no READY for a cell just seen down. No webcam: exactly the Comp TeleOp.
  MANUAL uses no camera. `CameraTeleOpSimTest`.
  `opmodes/CameraView` ("🐝 Camera View", the team 2026-12-28; never run on a robot) sends the hive camera's picture live to
  Panels' Camera Stream widget from INIT and lists the tags read; it moves nothing (`CameraViewSimTest`).
  **New autos:** extend `auto/V2AutoBase` (INIT, aiming, log and the guaranteed park are done; an auto writes only `startPose()` and `routine()` from named blocks). `auto/PracticeAuto` ("🐝 Practice Auto", 2026-12-29, SET FROM SIM, never run on a robot) is the example to copy: preloads, garden, 4 more, park; `PracticeAutoTest`, RED and BLUE. The beginner's guide to the hood table, shooter tuning and autos is `docs/guides/Daniel-Robot-Guide.pdf`, built by `docs/guides/source/make_guide.py`. The A4 tick-box version to print, front and back, is `docs/guides/Daniel-Checklist.pdf` (`make_checklist.py`, same folder; it takes its page numbers from the guide).
  **V2 one-tip auto:** `auto/OneTipV2Auto` ("🐝 V2 One Tip", the team 2026-12-13): the two-tip's start and preload volley (tip 1), then straight to the two-tip's `PARK` by the same park leg, no pickups; the two-tip's guaranteed-park numbers (a stuck or timed-out park leg is started again, never given up; `Auto/parkReason`); `OneTipV2AutoTest` (physics, RED and BLUE) writes `build/sim/v2-one-tip-<alliance>-physics.rlog`.
  **V2 park-only auto:** `auto/CornerParkV2Auto` ("🐝 V2 Corner Park", the team 2026-12-13): starts square in the corner LEFT of the loading zone (RED: north-west; `V2AutoPoses.CORNER_START`, SET FROM SIM, check it on the field), strafes right without turning and parks across the zone's left (north) tape line, back 2 in off the wall (`CORNER_PARK`); no shots; `CornerParkV2AutoTest` writes `build/sim/v2-corner-park-<alliance>.rlog`.
  **V2 auto:** `auto/TwoTipV2Auto` ("🐝 V2 Two Tip"), points in `auto/V2AutoPoses`, legal shooting
  spots in `auto/V2ShootingZone`. a GUARANTEED 2 tips (the team, 2026-12-13): 4 preloads tip the first cell (needs 3), then all 12 more go at the second (needs 8): garden 4, flower 1's 4, and flower 0's 4 as the assurance shot, so tip 2 survives up to 4 of the 8 missing (`V2AutoMatchTest.theAssuranceShotTipsTheSecondCellWhenTwoOfItsEightMiss`; with all 8 in, the sim counts the 4 assurance pollen as misses); park leg from about 25.7 s, parked by about 27.5 s (sim, match time, with the 2026-12-12 Foresight numbers); the start turn runs on into the garden sweep,
  and the corner turn-out on up to flower 1, as two chained paths with no stop between (the test
  checks it), and the park leg brakes early so it stops on the spot (`PARK_DECEL_CONSTRAINT`); one Pedro Bezier per leg,
  each with ONE heading interpolation. The turret is aimed in INIT; the robot never turns just to shoot:
  it fires both north volleys from one spot in front of flower 1 facing EAST, 90 deg right of the flower (the team, 2026-12-12: on the robot the turret does not get much past 90 deg right), so the turret is about 75 deg right ; the turret never goes past +-90 deg in the whole auto (`TwoTipV2Auto.AUTO_TURRET_MAX_DEG`, MEASURED: the servos travel about 180 deg; between volleys it holds the next volley's angle; `V2AutoMatchTest` checks it, RED and BLUE); it turns left to face the flower, collects, and backs straight out turning right again for tip 2, then after flower 0 comes back to the same spot for the assurance volley;
  shoots the preloads from the start spot (cell straight ahead); sweeps the garden riding the south wall (aimed `V2AutoPoses.GARDEN_WALL_PRESS_IN` 0.75 in into it so it presses flat, the team 2026-12-12; and 2 in deeper into the corner, `GARDEN_SWEEP_END` x -61; the sim walls are solid and wall contact is allowed only in the collect legs); takes
  each flower square and centred; keeps the flower bar stowed on every crossing; and parks facing
  east across the loading zone's SOUTH tape line (the red box on the west wall; the team's sketch,
  2026-12-13), its back 2 in off the wall (`V2AutoPoses.PARK`, `PARK_WALL_GAP_IN`). The park is
  guaranteed (the team, 2026-12-13, a ranking point): the last `TwoTipV2Auto.PARK_RESERVE_S` 4 s are
  the park's, whatever it is doing then; a drive leg that runs past `LEG_TIMEOUT_S` or stops moving for
  `STUCK_S` is given up for the park; flower 0 is gone for only with `LAST_FLOWER_TIME_NEEDED_S` left
  before the reserve, and its assurance volley only with `ASSURANCE_TIME_NEEDED_S` (else park with the
  pollen aboard); every park leg runs out along the lane west of the hive (`PARK_LANE_X`); the reason
  is logged as `Auto/parkReason`. `sim/V2AutoMatchTest` runs it as a match (RED twice, BLUE) and
  writes `build/sim/v2-auto-<alliance>.trace.csv`; its physics test (real balls, real hive) writes
  `build/sim/v2-auto-<alliance>-physics.rlog`. **Auto videos are AdvantageScope recordings** of that
  log with the V2 robot model `advantagescope/Robot_BioHORS_V2` (built from the STEP by
  `advantagescope/tools/step_to_glb_v2.py`, copied to `%APPDATA%/AdvantageScope/userAssets`; turret,
  flywheel and flower bar move, logged by `BioHorsV2Sim.robotComponents`), not the GIFs. Hood: fixed 18 deg
  (`V2HoodSweepTest`, physics), auto flywheel `V2Constants.AUTO_SHOOTER_RPM` 3150 for the whole auto, both V2 autos, with teleop's volley boost on every volley (SET BY HAND, the team 2026-12-13 in Panels; 3120 before that; 3000 from 2026-12-12, on the
  robot; was 2830 SET FROM SIM; the V2 sim's grip `ShotModel.V2_GRIP_EFFICIENCY` is calibrated from it). The V1 classes below stay for the V1 sim tests.
- **V2 hive camera (2026-12-23, OFF: `V2Constants.HIVE_CAMERA_ENABLED` false; never run on a robot):** a
  Logitech C270 (`Webcam 1`, NEEDS CONFIRMATION) meant for the turret, looking the way it shoots and pitched up,
  in `V2TeleOp` only (the Camera TeleOp turns it on whatever the flag). Off, the webcam is never looked up and the teleop is unchanged. `vision/HiveCamera` is the
  swappable part (a Limelight would be another implementation, made in `V2TeleOp.createHiveCamera()`);
  `vision/WebcamHiveCamera` is the SDK's AprilTag processor (a missing webcam is only a screen line);
  `vision/HiveVision` is the maths, no hardware: which cell is up, an x / y offset ADDED to the Pinpoint's pose
  (never written to the Pinpoint; heading stays the Pinpoint's) and a turret trim. Not the SDK's `robotPose`: its
  BIOBUZZ clusters are all at (0, 0, 0). A sighting counts only if the hive, taken as resting at 30 deg, puts the
  camera at its mount's pitch, roll and height, so a swinging hive (or a WRONG MOUNT NUMBER) changes nothing.
  PoseSanity checks the Pinpoint's own pose; hold-X clears offset and trim; MANUAL uses neither. The aim still
  picks the cell by the robot's half of the field, not by which cell is up. The tags are on the underside, so
  they are seen only from the side of the cell that is UP. Pitch 42 deg up (SET FROM SIM, 2026-12-23): all four of the up
  cell's tags from every `V2ShootingZone` spot (`HiveVisionTest`), from about 2 to 6 ft from the tags; further out it
  sees nothing, and the down cell is mostly out of view, so count on neither.
  Every other `HIVE_*` mount number and tolerance is a PLACEHOLDER, and the real pitch must be measured; how to measure them: `docs/TUNING.md` 8b. Log keys
  `Vision/*` (only when on); `Drive/xIn`, `yIn` are then the corrected pose. Tests: `sim/HiveVisionTest`,
  `sim/V2HiveCameraSimTest`, on `sim/HiveCameraSim` (tags from SimLoop's own geometry; do not build them from
  `HiveVision`, or a shared mistake passes).
- **Shot Lab** (2027-01-01; NEVER RUN ON A ROBOT): `.\gradlew.bat shotLab` opens a window (docs/SHOT_LAB.md): drag the robot, see the ball's
  flight, IN / OUT and the inches it clears the opening by, the room for error in speed and aim, a heat map of today's Comp TeleOp, and
  Best shot / Best aim. One shot for everything: `sim/ShotCalc` (ShotTableTest.seats and RobotVolleysTest go through it; air drag a
  parameter of `BiobuzzPhysicsWorld.physics`, 0 by default, as every calibration was found). `sim/ShotFit` fits grip and drag to
  `docs/data/robot-volleys.csv` (new columns optional, at the end) and says drag cannot be told from one distance band. Saved spots
  (`docs/data/shot-spots.csv`) build a table for the robot, refused if any point misses in the physics; `aim/ShotMap` reads it
  (`assets/shot-map.csv`), used by V2TeleOp only with `V2Constants.SHOT_MAP_ENABLED` (OFF; Panels Switches), in turret mode with a good
  position; off is identical to 455ea3a (`ShotMapOffTest`, a recorded trace). Window in `simdesktop` (`ShotLabWindow`), controller
  `sim/ShotLab`. The Lab's rpm are the real robot's (`ShotLab.ROBOT_GRIP`, CALIBRATED FROM ROBOT).
- **Servo motion profiles (the team, 2026-12-29: "all servos need motion profiling"):** V2's turret, hood and
  flower bar speed up, cruise and slow down (`subsystems/MotionProfile`, `ProfiledServo`; the turret's in
  `TurretController`), so every loop, INIT included, must call `robot.updateServos()` (`updateMechanisms` does) or
  they stop part way; `robot.stop()` sends the hood and bar whole (`finishMove`), as no loops follow.
  **The turret is gentler still (the team, 2026-12-30: an Axon broke; the cause is not known):** one speed and
  acceleration limit on everything its servo is sent, tracking included (300 deg/s, 1500 deg/s^2 since 2026-12-31: 180 and 500 left it more than 10 deg behind for a third of a run), so it trails a
  turning robot a little and never goes past the aim; at rest it is sent nothing until the aim moves
  `TURRET_QUIET_DEG` (0.3); it is written only in `TurretController.update()`; STOP leaves it where it is, and the next
  OpMode starts from there (`OpMode.blackboard`, `biohors.turretDeg`). Do not write the turret servo any other way
  (`TurretControllerTest`). `V2Constants.SERVO_PROFILES_ENABLED` (Panels' Switches) turns it off; every speed and
  acceleration is a PLACEHOLDER (`docs/TUNING.md` 8f). In sim it costs the bar 0.1 s. Not profiled:
  the gate (it snaps: the team, 2026-12-29, "the same way it was yesterday"), `ServoRangeTest`, the lights, V1.
- **Turret jam protection (the team, 2026-12-30; never run on a robot):** `subsystems/TurretGuard` reads the Axon's
  position wire (Analog Input `turretPosition`; `Servo.getPosition()` only repeats the last command) and
  `TurretController` cuts the servo's signal when it is jammed or turns by itself (`TURRET_JAM_*`, `TURRET_STALL_*`,
  PLACEHOLDER): red light, a rumble, TURRET JAMMED; hold X or MANUAL tries again (`retry()`). OFF until that input is in
  the configuration AND `TURRET_SENSE_*` (NaN) are set from Turret Mesh (`docs/TUNING.md` 8g). With it on, the first
  move after power-on starts from the turret's real angle. Tests: `TurretGuardTest`, `TurretJamSimTest`.
- **Panels (2026-12-28):** ONLY the four classes in `panels/` are `@Configurable`: `Shooter`, `Shots`, `Switches`,
  `TurretHoodFlower` (at most 10 flat fields each, ordered by `@Sorter`; the team wants no long drop-downs, and
  `PanelsPagesTest` checks it). They mirror the real numbers, which stay in `V2Constants` and the rest; `PanelsPages.sync()`
  copies both ways, in `BioHorsV2Robot`'s constructor and every loop. Sloth runs the OpModes on a second copy of the team's classes, which Panels cannot see; `PanelsTwin` keeps the pages' two copies the same (2026-12-31: before it, nothing typed into Panels reached the robot). To expose a number, add a field and one line in
  `PanelsPages`; never put `@Configurable` anywhere else. `tuning/ShooterLiveTuning` ("🐝 Shooter Live Tuning") tunes one
  or both shooter motors by hand from the Shooter page (`docs/TUNING.md` 8e).
- **Hardware names** (must match the Robot Controller config, and the fakes in every sim test):
  - Drive: `frontLeft`, `backLeft`, `frontRight`, `backRight` (`frontLeft` and `backLeft` REVERSE in software, set by driving the V2 robot)
  - Intake: `intakeLeft`, `intakeRight`
  - Shooters: `shooterRight` = pollen, `shooterLeft` = nectar (pollen side assumed, not yet confirmed)
  - Gates: `gateRight` = pollen, `gateLeft` = nectar (confirmed)
  - Flower bar: `flowerLeft`, `flowerRight` (two servos facing away from each other; the right one
    is REVERSE in `FlowerBarController`). In total: 4 servos, 2 intake motors, 2 shooter motors with
    a velocity controller each, 4 drive motors. Both intake motors have encoders: `IntakeLoadSensor`
    counts the pollen aboard from how much the intake slows (`docs/TUNING.md` 4c).
  - Odometry: `pinpoint`
- **Subsystems:**
  - `DriveController`: mecanum mixing from stick inputs; inputs and outputs are unitless powers in [-1, 1].
  - `IntakeController`: both intake motors at one power in [-1, 1].
  - `ShooterController`: one shooter motor under a custom PIDF velocity loop; target and measured speed
    in flywheel RPM; settings in a per-shooter `Config`.
  - `GateController`: one gate servo; positions are servo units in [0, 1].
  - `MechanismConstants`: hardware names, shooter directions, and every shooter/gate number.
  - `pedro/Constants`: Pinpoint localizer, mecanum drivetrain, and `createFollower` for Pedro autos.
    Pedro distances are inches, headings radians.
  - `robot/BioHorsRobot`: builds every subsystem from one HardwareMap (teleop, auto and sim all use it).
  - `aim/`: `FieldTargets` (hive cell coordinates), `AimController` (chassis-yaw aim; DriveController yaw
    is POSITIVE CLOCKWISE, field headings are CCW), `Alliance`, `PoseHandoff` (auto -> teleop via
    `OpMode.blackboard`).
  - Field frame everywhere (aim, autos, sim): origin at field centre, inches, +X toward the audience's
    right (BLUE side), +Y away from the audience, heading radians CCW from +X. BLUE is the point mirror
    of RED: (x, y, h) -> (-x, -y, h + pi).
- **Sim config lives in:** `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/sim/BioHorsSim.java`
  (fake devices under the real names, mecanum plant, fake Pinpoint, shooter motors, gate servo plants).
  The `simloop-starter/` example is still installed as the install check.
- **Zenith autos:** `autos/` (robot `robot-v2.json`, field, waypoints, `v2-one-tip.auto.json` + `-blue`), linked
  by `zenith.json` (command library Ivy, robot class `zenith/BioHorsV2ZenithRobot` on `BioHorsV2Robot`,
  verbs in `zenith/V2ZenithCommands` wrapping `V2Commands` / `AutoVolley`; `V2ZenithAutoMatchTest`, RED and BLUE).
  The V1 routes are retired to `autos/v1/` and, with the SolversLib `zenith/BioHorsZenithRobot`, run only in the V1 sim tests. Use the `build-auto` skill and
  read `.claude/skills/build-auto/references/robot.md` first. Edit with the Zenith MCP tools (`.mcp.json`),
  or `npx zenith ... --json`; then `npx zenith deploy` and `codegen`. No mid-path markers (Pedro 3.0.2 lacks
  `Follower.curveCompletion()`, which Zenith v0.1.2's marker runner calls).
- **Optimization loop:** `.claude/skills/run-loop` (SimLoop's `loop` package: edit, replay, score, gate,
  keep last-best). User-started only, with `/run-loop`. For a V2 Zenith auto objective, the envelope must include
  a match test like `V2ZenithAutoMatchTest` written for that auto (its checks are
  `v2-one-tip`'s; `zenith sim` alone only checks the auto finishes) plus the build-auto skill's step 12
  items it does not assert (strafing under 20 %; `v2-one-tip` does not meet it: its park leg, copied from
  `OneTipV2Auto`, is 98 % sideways by `zenith validate`'s STRAFE_FRACTION), and
  no edit may change a PLACEHOLDER shot or sim constant to score higher.
- **Hand-written auto:** `auto/TwoTipStateMachineAuto` runs the same route as the retired V1 Zenith auto (`autos/v1/two-tip.auto.json`) with
  Pedro paths and an explicit state machine (`auto/AutoMechanisms` has one state machine per
  mechanism). Its points live in `auto/AutoPoses`, copied from the Zenith draft; `AutoPosesTest`
  keeps them equal (`StateMachineAutoMatchTest`'s match test has been `@Disabled` since PR #95).
- **Sim tests live in:** `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/sim/` (`MainHorsTeleOpSimTest`, `ZenithAutoMatchTest` for V1; `V2ZenithAutoMatchTest` for the V2 Zenith autos).
  Run OpModes with `OpModeRunner.forTeamClass(...)` and `.teamPackages("org.firstinspires.ftc.teamcode.",
  SimClockLoader.PEDRO_PATHING)` so the code's timers read sim time; pass data in through `OpMode.blackboard`.
- **Conventions we hold to:**
  - Nothing on this robot is tuned yet. Every number carries a provenance label in a comment:
    `MEASURED`, `SET BY HAND`, `SPEC`, `NEEDS MEASUREMENT`, `CARRIED OVER`, `PLACEHOLDER`, `APPROX`,
    `SET FROM SIM`, `SET FROM EDITOR`, `CALIBRATED FROM SIM`, `CALIBRATED FROM ROBOT`. Never invent a
    value or present a placeholder as measured. Plant numbers in sim tests follow the same rule.
  - Make every new sim test fail once on purpose before trusting it.
  - Auto is pollen only; nectar is teleop/endgame only. AUTO is 30 seconds, hard cutoff.
  - Work on branches and open PRs (Greptile reviews each one). Never push to `main`.
  - Do not touch the MAINHORS26 repository. HORS-Pedro was only the seed.
