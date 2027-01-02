package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aim.AimController;
import org.firstinspires.ftc.teamcode.aim.AimVelocityFilter;
import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.ShotMap;
import org.firstinspires.ftc.teamcode.aim.ShotTable;
import org.firstinspires.ftc.teamcode.aim.PoseHandoff;
import org.firstinspires.ftc.teamcode.aim.PoseSanity;
import org.firstinspires.ftc.teamcode.commands.V2Commands;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.panels.PanelsPages;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.DriveController;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.StowNudge;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.utilities.Edge;
import org.firstinspires.ftc.teamcode.utilities.EndgameAlerts;
import org.firstinspires.ftc.teamcode.utilities.LowBatteryWarning;
import org.firstinspires.ftc.teamcode.utilities.PreMatchCheck;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;
import org.firstinspires.ftc.teamcode.vision.HiveCamera;
import org.firstinspires.ftc.teamcode.vision.HiveLocalizer;
import org.firstinspires.ftc.teamcode.vision.HiveSighting;
import org.firstinspires.ftc.teamcode.vision.HiveVision;
import org.firstinspires.ftc.teamcode.vision.WebcamHiveCamera;

import java.util.List;

/**
 * V2 teleop: one pollen shooter on a turret. The turret aims, so the chassis does not have to.
 *
 * Controls, gamepad1 (the driver):
 *   Left stick ............ drive (forward / strafe); right stick X turns
 *   (always) .............. the turret tracks our hive's cell on this half of the field, every loop.
 *   Right / left bumper ... nudge the turret's aim RIGHT / LEFT by TURRET_NUDGE_STEP_DEG a press, up
 *                           to TURRET_NUDGE_MAX_DEG either way. The nudge stays until an X reset.
 *                           With no usable pose the turret holds its last aim and the bumpers
 *                           still offset it from there.
 *   B ..................... GATE toggle, only with V2Constants.GATE_TOGGLE_ON_B on (off) or in the
 *                           V3 Testing TeleOp: opens the gate; B again closes it. The gate only: the
 *                           intake and transfer run on the triggers, and the shooter's speed does
 *                           not change. The telemetry says READY when the shooter is at speed and
 *                           the turret on target.
 *   Y ..................... VOLLEY (VolleySequence, as V1): shooter at full speed, and once it is
 *                           there (or after VolleySequence.SPINUP_TIMEOUT_S) the gate opens and the
 *                           intake and transfer feed for VolleySequence.FIRE_WINDOW_S (the target
 *                           up VolleySequence.BOOST_RPM_PER_SHOT a pollen, so the last is not short), then it
 *                           closes. Y again cancels.
 *   A ..................... flower bar DOWN (collect from a flower) / STOWED. While it is down the
 *                           drive is capped at MainHorsTeleOp.BAR_DOWN_SPEED_CAP.
 *   Right trigger ......... intake in (the transfer runs at TRANSFER_INTAKE_POWER meanwhile)
 *   Left trigger (hold) ... outtake, once held OUTTAKE_DELAY_S (1.5 s; at once in the V3
 *                           Testing TeleOp): intake and transfer both
 *                           run out until it is let go. In MANUAL: V1's chassis
 *                           auto-aim instead (the robot turns to face our hive's cell, the driver
 *                           keeps the translation; nothing with a bad pose, then aim by hand).
 *   Dpad down ............. shooter OFF / back ON (either driver); OFF also cancels a volley.
 *                           Pollen aboard does not turn it back on; a Y volley does.
 *   Dpad left / right ..... shooter full-speed rpm - / + (gamepad1 only)
 *   Dpad up ............... hood one step higher (V2Constants.HOOD_TELEOP_STEP), either driver;
 *                           a tap of X puts it back down to the auto's setting (HOOD_AUTO_POS).
 *                           The hood starts there at PLAY. OFF for now: the hood servo was removed
 *                           (V2Constants.HOOD_ENABLED false), so dpad up and an X tap do nothing to it.
 *   X (hold) .............. RESET in the same corner as V1 (MainHorsTeleOp's RESET spot, held
 *                           RESET_HOLD_S): the pose snaps to it, the nudge clears, the turret
 *                           centres for RESET_TURRET_HOLD_S, and the lights hold BLUE for
 *                           V2Constants.LIGHT_RESET_HOLD_S (5 s), even over a fault's red.
 *   X double-tap .......... MANUAL mode on / off (two presses within DOUBLE_TAP_S, either driver;
 *                           never a reset). The fail-safe: the turret is locked forward (no
 *                           tracking, nudge or lead), the shooter, B, Y and the rpm trim work as
 *                           always, and gamepad1's left trigger aims the chassis (above). Two short
 *                           rumbles going in, one long coming out, and "MANUAL" on the telemetry;
 *                           no light colour. Double-tap again: turret tracking resumes and the
 *                           left trigger outtakes again.
 *
 * Gamepad2 (the second driver), as V1's: B, Y, X, both bumpers, dpad down and right trigger do
 * what gamepad1's do: the bumpers nudge the turret, X held resets, X double-tapped toggles MANUAL.
 * Its A does nothing (it outtook until 2026-12-20; gamepad2 has no outtake). Left trigger: the flower bar is DOWN while it is pulled
 * and STOWED when let go. Its dpad up raises the hood; its sticks and dpad left / right do nothing. Either driver's last
 * move wins.
 *
 * Shooter: off in INIT; from PLAY it idles at V2Constants.SHOOTER_IDLE_RPM (2000), and runs at full
 * speed (V2_SHOOTER's targetRpm plus the trims) while any pollen is aboard or through a Y volley
 * (the team, 2026-12-12). With V2Constants.SHOOTER_ALWAYS_FULL on it holds full speed all the
 * time instead. Dpad down turns it off either way. Pollen aboard is found while the
 * transfer runs (TransferBallSensor). Nothing runs by itself at PLAY: the PLAY check (intake and
 * transfer inward for BALL_PROBE_S) is OFF (V2Constants.BALL_PROBE_AT_PLAY); when on, either
 * driver's intake, outtake or fire ends it for good.
 *
 * Guards (V1's, on V2):
 *   - The pose is INVALID when the Pinpoint is not READY, is not a number, is off the field or
 *     jumped further than the robot can drive (PoseSanity; the off-field check is OFF in V2,
 *     V2Constants.POSE_CHECK_OFF_FIELD, the team 2026-12-12). The Shot line says why and nothing is
 *     READY, until the Pinpoint is READY again (or, for a PoseSanity fault, an X reset). On a
 *     PoseSanity fault the turret still aims from the Pinpoint's pose
 *     (V2Constants.TURRET_AIM_THROUGH_POSE_FAULT); it holds where it is only with no usable pose.
 *   - Shooter fault: once the shooter's encoder reads nothing or backwards while driven
 *     (ShooterController.encoderFault, latched), the gate stays shut and nothing is fed into a
 *     flywheel whose speed nobody can read. One long left-side rumble when it latches. TEMPORARY:
 *     with V2Constants.GATE_TOGGLE_IGNORES_SHOOTER_FAULT on, B still opens and closes the gate
 *     (bench work with the shooter unplugged).
 *   - Endgame: three short rumbles as the endgame starts and one long one FINAL_WARNING_S before the
 *     end (EndgameAlerts, timed from PLAY), and a countdown on the Shot line.
 *   - LOW BATTERY (LowBatteryWarning) and SLOW LOOP (MainHorsTeleOp.SLOW_LOOP_MS) on the Shot line.
 *   - INIT shows the pre-match check (PreMatchCheck, V2 lines) and the Pinpoint's status in words.
 * Hive camera (vision/, OFF: V2Constants.HIVE_CAMERA_ENABLED): shows which cell of our hive is up,
 * adds an x / y correction to the Pinpoint's pose and trims the turret, from the tags under the hive.
 * PoseSanity still checks the Pinpoint's own pose. A hold-X reset clears the correction and the trim;
 * MANUAL, the fail-safe, uses neither. With the camera missing the teleop runs as without it.
 * Before PLAY: dpad left = RED, dpad right = BLUE (an auto's choice and pose are picked up);
 * A switches the flower bar tuning between its stowed and down positions (the bar goes there), and
 * dpad up / down move that one back or up / forward or lower (V2Constants.FLOWER_BAR_STOWED, _DOWN);
 * the bar is stowed at PLAY.
 *
 * Daisy-chained indicator lights (one Servo named light, IndicatorLights): RED while a shooter fault or an invalid pose stops the
 * shot; steady GREEN when READY with FOUR pollen aboard (the team, 2026-12-14: green at four only),
 * two GREEN blinks when a volley fires at speed and then PURPLE, PURPLE otherwise, also in INIT
 * when the pre-match check passes (RED when it fails). A short rumble on both pads marks READY
 * (at most once every READY_CUE_COOLDOWN_S); BLUE
 * holds for 5 s on an X reset, over red too. The last 10 s blink purple / yellow, 1 s each, over everything (park!).
 * Four aboard (a rumble, and the green) comes from the intake current (IntakeCurrentSensor): calibrate
 * INTAKE_EMPTY_AMPS / INTAKE_FULL_AMPS from the "Intake amps" line first.
 *
 * Code (Ivy, commands/README.md): each button press schedules a command from V2TeleOpCommands
 * (Y volley, dpad down, trims, hood, B, A and gamepad2's bar, bumpers, X tap / double tap / reset),
 * which owns the driver state they change. Instant commands act inside Scheduler.schedule(), at the
 * same point of the loop as before; Scheduler.execute() runs after robot.updateMechanisms(), so the
 * Y volley's VolleySequence updates with this loop's shooter as it always did. The drive, turret
 * aim, intake / transfer / gate mix, shooter speed, lights and cues stay plain per-loop code, not
 * commands: they are continuous, and read each other in a fixed order. The loop's parts: TurretAim (the turret), DriverCues (rumbles and lights), DriverScreen (the
 * Driver Station) and TeleopLog (the match log), each given the loop's shared values in one
 * TeleopFrame, and called in the order this loop always ran them.
 */
// No group: ungrouped OpModes are listed first on the Driver Station.
@TeleOp(name = "🐝 Comp TeleOp")
public class V2TeleOp extends LinearOpMode {

    private static final double TRIGGER = 0.3;
    private static final int LOOP_TIME_WINDOW = 50;
    /** The rumble when a camera localize has worked, ms. PLACEHOLDER. */
    private static final int RELOCALIZED_RUMBLE_MS = 400;
    /** Short rumbles when the camera button cannot work (no camera, or MANUAL). PLACEHOLDER: MANUAL itself uses two. */
    private static final int CAMERA_REFUSED_BLIPS = 3;

    /** One bumper press turns the turret's aim this far, degrees. SET BY HAND (the team, 2026-12-06:
     *  V1's 1 deg was too small to see on the turret). */
    public static double TURRET_NUDGE_STEP_DEG = 2.0;
    /** The nudge stops at this many degrees either way. SET BY HAND (the team, 2026-12-06; V1's was 10). */
    public static double TURRET_NUDGE_MAX_DEG = 20.0;
    /** The READY rumble comes at most this often, seconds, so a speed wobbling at its
     *  tolerance does not stutter them. CARRIED OVER (V1's RUMBLE_COOLDOWN_S). */
    public static double READY_CUE_COOLDOWN_S = 1.2;
    /** After an X reset the turret holds forward (0 deg) this long, then tracks again, seconds.
     *  CARRIED OVER (2026-12-12) from the old LIGHT_RESET_HOLD_S 0.9, which drove the turret until
     *  the light's blue went to 5 s: the turret must not stay frozen that long. */
    public static double RESET_TURRET_HOLD_S = 0.9;
    /** Two X presses this close together, seconds, toggle MANUAL mode. SET BY HAND (2026-12-12):
     *  short enough that the hold-X reset (MainHorsTeleOp.RESET_HOLD_S) is never mistaken for it. */
    public static double DOUBLE_TAP_S = 0.4;
    /** Gamepad1's left trigger outtakes only once it has been held this long, seconds (so a brush of
     *  the trigger does not throw pollen out). SET BY HAND (the team, 2026-12-31; 2.0 from 2026-12-20). The V3 Testing TeleOp has no
     *  delay (the team, 2026-12-29). */
    public static double OUTTAKE_DELAY_S = 1.5;
    /** How often the Driver Station screen is rebuilt, seconds. PLACEHOLDER: the Driver Station shows
     *  a new screen every 250 ms (the SDK's default transmission interval), so 0.1 s loses nothing a
     *  driver can see; building it every loop only cost loop time. */
    public static double TELEMETRY_PERIOD_S = 0.1;
    // The pose change gives a velocity only across a loop this long, seconds (V1's guard).
    private static final double MIN_VELOCITY_DT_S = 1e-4;
    private static final double MAX_VELOCITY_DT_S = 0.25;

    /** The localizer's own field velocity, in/s; null when it has none. */
    private static Velocity velocityOf(Localizer localizer) {
        try {
            return localizer.velocity();
        } catch (Exception e) {
            return null;
        }
    }

    @Override
    public void runOpMode() {
        // Ivy's Scheduler is static: clear whatever an earlier OpMode left in it.
        Scheduler.reset();
        BioHorsV2Robot robot = new BioHorsV2Robot(hardwareMap, telemetry);
        HiveCamera hiveCamera = V2Constants.HIVE_CAMERA_ENABLED || cameraAim() ? createHiveCamera() : null;
        robot.setDriveCoast(practice());
        try { runRobot(robot, hiveCamera); }
        finally {
            try {
                Scheduler.reset();   // drops the commands without ending them: robot.stop() stops the motors
                robot.stop();
            }
            finally {
                RlogTelemetry.stop();
                if (hiveCamera != null) hiveCamera.close();
            }
        }
    }

    /** True in the V3 Testing TeleOp: easier on the battery, not for matches (see V3TestingTeleOp). */
    protected boolean practice() {
        return false;
    }

    /** True in the Regression TeleOp: the driver sets the speed and the hood by hand (see RegressionTeleOp). */
    protected boolean findingShots() {
        return false;
    }

    /** True in the Camera TeleOp: the camera is always asked for, and corrects the heading too. */
    protected boolean cameraAim() {
        return false;
    }

    /** The Camera TeleOp's button on either pad: B, or the touchpad (which only PlayStation pads have). */
    private boolean cameraButton() {
        return gamepad1.b || gamepad2.b || gamepad1.touchpad || gamepad2.touchpad;
    }

    /** The hive camera, asked for only with V2Constants.HIVE_CAMERA_ENABLED on (or cameraAim). Another camera (or the
     *  sim's) goes here. */
    protected HiveCamera createHiveCamera() {
        return new WebcamHiveCamera(hardwareMap);
    }

    private void runRobot(BioHorsV2Robot robot, HiveCamera hiveCamera) {
        Localizer localizer = Constants.createLocalizer(hardwareMap);
        PoseSanity poseSanity = new PoseSanity(Math.max(Constants.MAX_FORWARD_IN_PER_S, Constants.MAX_STRAFE_IN_PER_S));
        // The robot's field velocity for the moving-shot lead, smoothed and clamped as on V1.
        AimVelocityFilter velocityFilter = new AimVelocityFilter(MainHorsTeleOp.AIM_VELOCITY_ALPHA,
                Math.max(Constants.MAX_FORWARD_IN_PER_S, Constants.MAX_STRAFE_IN_PER_S));
        Pose lastPose = null;

        Alliance alliance = PoseHandoff.savedAlliance() != null ? PoseHandoff.savedAlliance() : Alliance.RED;
        double[] saved = PoseHandoff.savedPose();
        PoseHandoff.clearPose();
        boolean poseFromAuto = saved != null;
        localizer.setPose(poseFromAuto ? new Pose(saved[0], saved[1], saved[2])
                : MainHorsTeleOp.defaultStartPose(alliance));

        StowNudge barNudge = new StowNudge(V2Constants.FLOWER_BAR_NUDGE_STEP, gamepad1.dpad_up, gamepad1.dpad_down);
        boolean tuneDown = false;
        Edge initA = new Edge(gamepad1.a);
        while (opModeInInit()) {
            // Flower bar tuning on the bench: A switches between the stowed and the down position
            // (the bar goes there); dpad up moves it back / up, dpad down forward / lower. Lasts
            // until the robot app restarts; copy the numbers into V2Constants to keep them.
            boolean aPressed = initA.rose(gamepad1.a);
            if (robot.flowerBar != null) {
                if (aPressed) {
                    tuneDown = !tuneDown;
                    robot.flowerBar.setDown(tuneDown);
                }
                double was = tuneDown ? V2Constants.FLOWER_BAR_DOWN : V2Constants.FLOWER_BAR_STOWED;
                double now = barNudge.update(was, gamepad1.dpad_up, gamepad1.dpad_down);
                if (now != was) {
                    if (tuneDown) V2Constants.FLOWER_BAR_DOWN = now;
                    else V2Constants.FLOWER_BAR_STOWED = now;
                    robot.flowerBar.setDown(tuneDown);
                }
                telemetry.addData("Flower bar stow", "%.3f%s", V2Constants.FLOWER_BAR_STOWED, tuneDown ? "" : "  <- dpad tunes");
                telemetry.addData("Flower bar down", "%.3f%s", V2Constants.FLOWER_BAR_DOWN,
                        tuneDown ? "  <- dpad tunes: just above the floor, never pressing on it" : "");
                telemetry.addLine("  A = tune stow / down, dpad up = back or up, dpad down = forward or lower;"
                        + " copy into V2Constants");
                PanelsPages.sync();
                robot.flowerBar.update();   // a Panels edit moves the bar at once
            }
            Alliance picked = gamepad1.dpad_left ? Alliance.RED : gamepad1.dpad_right ? Alliance.BLUE : alliance;
            if (picked != alliance) {
                alliance = picked;
                if (!poseFromAuto) localizer.setPose(MainHorsTeleOp.defaultStartPose(alliance));
            }
            telemetry.addData("Alliance", "%s (dpad left RED / right BLUE)", alliance);
            telemetry.addData("Pose", poseFromAuto ? "from the auto" : "default start (hold X in the reset corner after PLAY)");
            if (robot.pinpoint != null) robot.pinpoint.update();
            List<String> checks = PreMatchCheck.lines(robot);
            robot.lights.setFault(!PreMatchCheck.allOk(checks));
            robot.lights.update(false);   // check OK = purple, a failure red; green is only ready to shoot
            telemetry.addData("Check", PreMatchCheck.allOk(checks) ? "ALL OK" : "FIX BEFORE PLAY");
            for (String c : checks) telemetry.addLine("  " + c);
            if (hiveCamera != null) telemetry.addData("Hive camera", hiveCamera.status());   // never fails the check
            telemetry.addData("Status", "Initialized -- shooter OFF, gate CLOSED");
            telemetry.update();
        }
        if (isStopRequested()) return;
        // Never start the match with the bar left down from tuning it in INIT.
        if (robot.flowerBar != null) robot.flowerBar.setDown(false);

        FieldTargets.Cell cell = FieldTargets.upCellAtKickoff(alliance);
        // The button actions as Ivy commands, and the driver state they change (manual, shooterOff,
        // fullRpm, nudgeDeg, gateToggledOpen, hoodPos, the Y volley): see V2TeleOpCommands.
        V2TeleOpCommands cmds = new V2TeleOpCommands(robot, gamepad1, gamepad2);
        cmds.fixedHoodTable = practice();
        cmds.manual = findingShots();   // its turret stays forward; a double tap of X still toggles it
        VolleySequence volley = cmds.volleySequence;
        ElapsedTime sincePlay = new ElapsedTime();
        // The match log (SolversScope / AdvantageScope): a file on the Control Hub, and live on
        // port 5800 while RlogTelemetry.LIVE_SERVER is on. Time base: seconds since PLAY.
        RlogTelemetry.start("V2TeleOp", sincePlay::seconds);
        TeleopLog log = new TeleopLog();
        ElapsedTime loopTimer = new ElapsedTime();
        MainHorsTeleOp.LoopTimes loopTimes = new MainHorsTeleOp.LoopTimes(LOOP_TIME_WINDOW);
        boolean firstLoop = true;
        ElapsedTime stageTimer = new ElapsedTime();
        double previousLoggingMs = 0.0;
        boolean probeDone = !V2Constants.BALL_PROBE_AT_PLAY;   // the PLAY check, once over, stays over
        TurretAim turretAim = new TurretAim();
        DriverCues cues = new DriverCues(robot, gamepad1, gamepad2);
        LowBatteryWarning battery = new LowBatteryWarning();
        ElapsedTime xHold = new ElapsedTime();
        // MANUAL mode (double-tap X, cmds.manual): the turret locked forward, gamepad1's left trigger
        // turns the whole chassis to the cell as V1 did (MainHorsTeleOp's hold-to-aim), instead of outtaking.
        double lastXTapS = Double.NEGATIVE_INFINITY;   // seconds since PLAY of the last lone X press
        AimController chassisAim = new AimController();
        boolean xArmed = false;
        // Presses start at the buttons' state at PLAY, so a button still held is not a press.
        Edge xBtn = new Edge(gamepad1.x || gamepad2.x);
        Edge lbBtn = new Edge(gamepad1.left_bumper || gamepad2.left_bumper);
        Edge rbBtn = new Edge(gamepad1.right_bumper || gamepad2.right_bumper);
        Edge bBtn = new Edge(gamepad1.b || gamepad2.b);
        Edge yBtn = new Edge(gamepad1.y || gamepad2.y);
        Edge dpadDownBtn = new Edge(gamepad1.dpad_down || gamepad2.dpad_down);
        Edge dpadLeftBtn = new Edge(gamepad1.dpad_left);
        Edge dpadRightBtn = new Edge(gamepad1.dpad_right);
        Edge dpadUpBtn = new Edge(gamepad1.dpad_up || gamepad2.dpad_up);
        if (!V2Constants.SHOT_TABLE_ENABLED) robot.setHood(cmds.hoodPos);   // on, it goes straight to the distance's angle
        Edge aBtn = new Edge(gamepad1.a);
        DriverScreen screen = new DriverScreen(telemetry, robot, cmds, poseSanity, loopTimes, battery, gamepad1.back);
        Edge gp2Bar = new Edge(gamepad2.left_trigger > TRIGGER);
        Edge ltOuttakeBtn = new Edge(false);
        double ltOuttakeSinceS = 0.0;
        TeleopFrame f = new TeleopFrame();
        f.alliance = alliance;
        f.findingShots = findingShots();
        Edge hoodLowerBtn = new Edge(gamepad1.left_bumper), hoodHigherBtn = new Edge(gamepad1.right_bumper);
        HiveVision hive = hiveCamera == null ? null : new HiveVision();
        f.hiveCamera = hiveCamera;
        f.hive = hive;
        HiveLocalizer hiveLocalizer = hive == null || !cameraAim() ? null
                : new HiveLocalizer(hive, localizer.pose(), poseFromAuto);
        f.hiveLocalizer = hiveLocalizer;
        // The Camera TeleOp's own jump check, which a camera fix clears. poseSanity stays latched until
        // hold-X: it speaks for the Pinpoint's raw pose, which is what MANUAL drives by.
        PoseSanity cameraSanity = new PoseSanity(Math.max(Constants.MAX_FORWARD_IN_PER_S, Constants.MAX_STRAFE_IN_PER_S));
        boolean cameraPoseFaulted = false;
        Edge cameraBtn = new Edge(cameraButton());
        double poseFaultAtS = 0.0;

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();
            if (!firstLoop) loopTimes.record(dt * 1000.0);
            firstLoop = false;
            f.dt = dt;
            stageTimer.reset();
            RlogTelemetry.beginLoop();
            f.logBeginMs = stageTimer.seconds() * 1000.0;
            stageTimer.reset();

            localizer.update();
            Pose pose = localizer.pose();
            boolean poseUsable = robot.pinpointReady() && Double.isFinite(pose.x()) && Double.isFinite(pose.y())
                    && Double.isFinite(pose.heading());
            poseSanity.checkOffField = V2Constants.POSE_CHECK_OFF_FIELD;   
            if (poseUsable) poseSanity.check(pose.x(), pose.y(), sincePlay.seconds());
            boolean pinpointOk = poseUsable && poseSanity.fault().isEmpty();
            boolean poseOk = pinpointOk;
            // The hive camera's correction, on top of the Pinpoint's pose: PoseSanity (above) and the
            // velocity (below) stay on the Pinpoint's own. MANUAL is the fail-safe: no camera in it.
            Pose pinpointPose = pose;
            if (hiveLocalizer != null) {
                double nowS = sincePlay.seconds();
                List<HiveSighting> seen = hiveCamera.fresh();
                hiveLocalizer.update(nowS, poseUsable ? pose : null, robot.turret.commandDeg(), robot.turret.estimatedAngleDeg());
                hive.see(seen, nowS);
                boolean wasRelocalizing = hiveLocalizer.relocalizing();
                hiveLocalizer.see(seen);
                if (wasRelocalizing && !hiveLocalizer.relocalizing()) {   // found: both drivers feel it
                    gamepad1.rumble(RELOCALIZED_RUMBLE_MS);
                    gamepad2.rumble(RELOCALIZED_RUMBLE_MS);
                }
                // B or the touchpad, either driver: localize from the camera now; again to cancel. Not in
                // MANUAL (no camera in it), nor with the camera missing (nothing would ever be found): the
                // pad that pressed says so, and the Hive line says what is wrong with the camera.
                if (cameraBtn.rose(cameraButton())) {
                    if (!cmds.manual && (hiveCamera.working() || hiveLocalizer.relocalizing())) hiveLocalizer.relocalize();
                    else (gamepad1.b || gamepad1.touchpad ? gamepad1 : gamepad2).rumbleBlips(CAMERA_REFUSED_BLIPS);
                }
                cameraSanity.checkOffField = poseSanity.checkOffField;
                if (poseUsable) cameraSanity.check(pose.x(), pose.y(), nowS);
                if (!cameraSanity.fault().isEmpty() && !cameraPoseFaulted) poseFaultAtS = nowS;
                cameraPoseFaulted = !cameraSanity.fault().isEmpty();
                // A frame taken since the Pinpoint's pose jumped has put it right.
                if (cameraPoseFaulted && hiveLocalizer.lastFixS() > poseFaultAtS) {
                    cameraSanity.reset();
                    cameraPoseFaulted = false;
                }
                if (!cmds.manual) {
                    pose = hiveLocalizer.pose();
                    poseOk = poseUsable && !cameraPoseFaulted;
                    if (hiveLocalizer.tracking()) {   // the camera vouches for the pose, Pinpoint or not
                        poseUsable = true;
                        poseOk = true;
                    }
                }
            } else if (hive != null) {
                double nowS = sincePlay.seconds();
                if (poseUsable) {
                    hive.recordMotion(nowS, pose.x(), pose.y(), pose.heading(),
                            robot.turret.commandDeg(), robot.turret.estimatedAngleDeg());
                }
                hive.see(hiveCamera.fresh(), nowS);
                if (!cmds.manual) pose = new Pose(pose.x() + hive.offsetXIn(), pose.y() + hive.offsetYIn(), pose.heading());
            }
            // The turret may aim from a pose PoseSanity doubts, as long as the Pinpoint gives one.
            boolean turretPoseOk = poseOk || (V2Constants.TURRET_AIM_THROUGH_POSE_FAULT && poseUsable);
            if (turretPoseOk) cell = FieldTargets.cellForHalf(pose.y(), cell);
            f.poseUsable = poseUsable;
            f.poseOk = poseOk;
            f.turretPoseOk = turretPoseOk;
            f.cell = cell;
            f.searching = hiveLocalizer != null && !cmds.manual && hiveCamera.working() && hiveLocalizer.searching();
            f.cellDown = hiveLocalizer != null && !cmds.manual && hive.upCell(alliance) == cell.other()
                    && hive.upAgeS(alliance, sincePlay.seconds()) <= V2Constants.HIVE_UP_TRUST_S;
            // Floor distance from the turret pivot to the target cell's aim point, inches (NaN with no
            // finite pose): the telemetry's "Distance to cell" and the log's Shot/distanceIn.
            boolean poseFinite = !f.searching && Double.isFinite(pose.x()) && Double.isFinite(pose.y()) && Double.isFinite(pose.heading());
            double[] cellPoint = FieldTargets.cellAimPoint(alliance, cell);
            f.distanceIn = poseFinite ? TurretController.distanceToTargetIn(pose.x(), pose.y(), pose.heading(),
                    cellPoint[0], cellPoint[1]) : Double.NaN;
            // The Shot Lab's table (V2Constants.SHOT_MAP_ENABLED, off by default): only where today's table follows
            // the position (turret mode, a good position), and only where the table has the spot.
            f.mapAim = null;
            f.mapHoodDeg = Double.NaN;
            cmds.mapRpm = Double.NaN;
            if (V2Constants.SHOT_MAP_ENABLED && !cmds.manual && !findingShots() && turretPoseOk && poseFinite) {
                ShotMap map = shotMap();
                double c = Math.cos(pose.heading()), s = Math.sin(pose.heading());
                double pivotX = pose.x() + c * V2Constants.TURRET_X_OFFSET_IN - s * V2Constants.TURRET_Y_OFFSET_IN;
                double pivotY = pose.y() + s * V2Constants.TURRET_X_OFFSET_IN + c * V2Constants.TURRET_Y_OFFSET_IN;
                ShotMap.Shot mapShot = map == null ? null : map.at(alliance, cell, pivotX, pivotY);
                if (mapShot != null) {
                    f.mapAim = new double[] {mapShot.aimX, mapShot.aimY};
                    f.mapHoodDeg = mapShot.hoodDeg;
                    cmds.mapRpm = mapShot.rpm;
                }
            }

            // ----- Field velocity for the moving-shot lead, as on V1: the Pinpoint's own, else the
            // pose change over the loop; smoothed and clamped. None usable: zero this loop. -----
            double rawVx = Double.NaN, rawVy = Double.NaN;
            // In the Camera TeleOp a jump it has put right no longer stops the velocity.
            if (pinpointOk || (hiveLocalizer != null && !cmds.manual && robot.pinpointReady() && !cameraPoseFaulted)) {
                Velocity pv = velocityOf(localizer);
                if (pv != null && Double.isFinite(pv.vx) && Double.isFinite(pv.vy)) {
                    rawVx = pv.vx;
                    rawVy = pv.vy;
                } else if (lastPose != null && dt > MIN_VELOCITY_DT_S && dt < MAX_VELOCITY_DT_S
                        && Double.isFinite(lastPose.x()) && Double.isFinite(lastPose.y())) {
                    rawVx = (pinpointPose.x() - lastPose.x()) / dt;
                    rawVy = (pinpointPose.y() - lastPose.y()) / dt;
                }
                if (hiveLocalizer != null && !cmds.manual) {   // from the Pinpoint's directions to the field's
                    double cos = Math.cos(hiveLocalizer.turnRad()), sin = Math.sin(hiveLocalizer.turnRad());
                    double vx = cos * rawVx - sin * rawVy;
                    rawVy = sin * rawVx + cos * rawVy;
                    rawVx = vx;
                }
            }
            double[] velocity = velocityFilter.update(rawVx, rawVy);
            f.velocity = velocity;
            lastPose = pinpointPose;

            f.localizationMs = stageTimer.seconds() * 1000.0;
            stageTimer.reset();

            // ----- Drive (gamepad1), capped while the flower bar is down -----
            boolean barDown = robot.flowerBar != null && robot.flowerBar.isDown();
            f.barDown = barDown;
            double scale = barDown ? Math.min(1.0, MainHorsTeleOp.BAR_DOWN_SPEED_CAP) : 1.0;
            if (practice()) scale = Math.min(scale, V2Constants.PRACTICE_DRIVE_SCALE);
            // MANUAL + gamepad1 left trigger held + a usable pose: V1's chassis aim (MainHorsTeleOp),
            // turning the robot to face our hive's cell while the driver keeps the translation. With
            // a bad pose the trigger does nothing and the driver turns by hand.
            boolean ltHeld = gamepad1.left_trigger > TRIGGER;
            f.leftTriggerHeld = ltHeld;
            boolean chassisAiming = cmds.manual && ltHeld && poseOk;
            if (chassisAiming) {
                double[] target = FieldTargets.shotAimPoint(alliance, cell);
                double[] aimPoint = AimController.leadAimPoint(pose.x(), pose.y(), velocity[0], velocity[1],
                        target[0], target[1], V2Constants.BALL_GROUND_SPEED_IN_PER_S);
                double yaw = chassisAim.finishTurnCommand(pose.x(), pose.y(), pose.heading(), velocity[0], velocity[1],
                        aimPoint[0], aimPoint[1], sincePlay.seconds());
                // As V1: yaw has priority, translation gets only the headroom the aim yaw leaves.
                double a = DriveController.shapeTranslation(-gamepad1.left_stick_y) * scale;
                double l = DriveController.shapeTranslation(gamepad1.left_stick_x) * scale;
                // Practice caps the wheels themselves, turn included; the aim's gains stay as they are.
                double cap = practice() ? Math.min(1.0, V2Constants.PRACTICE_DRIVE_SCALE) : 1.0;
                yaw = Math.max(-cap, Math.min(cap, yaw));
                double room = cap - Math.abs(yaw);
                double used = Math.abs(a) + Math.abs(l);
                if (used > room && used > 1e-9) {
                    a *= room / used;
                    l *= room / used;
                }
                robot.drive.setDriveShaped(a, l, yaw, 1.0);
            } else {
                robot.drive.setDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, scale);
            }

            // ----- X: a double tap toggles MANUAL; a lone press puts the hood down and, held
            // RESET_HOLD_S in the reset corner (the same spot as V1), resets: the pose becomes the
            // reset spot, the turret centres, and both lights hold steady blue. -----
            boolean xNow = gamepad1.x || gamepad2.x;
            if (xBtn.rose(xNow)) {
                if (sincePlay.seconds() - lastXTapS <= DOUBLE_TAP_S) {
                    // A double tap toggles MANUAL; it never arms the hold-X reset.
                    Scheduler.schedule(cmds.manualToggle());
                    xArmed = false;
                    lastXTapS = Double.NEGATIVE_INFINITY;   // a third tap starts a new pair
                } else {
                    lastXTapS = sincePlay.seconds();
                    xHold.reset();
                    xArmed = true;
                    Scheduler.schedule(cmds.xTap());   // a tap of X also puts the hood back down
                }
            }
            if (!xNow) xArmed = false;
            if (xArmed && xHold.seconds() >= MainHorsTeleOp.RESET_HOLD_S) {
                xArmed = false;
                localizer.setPose(MainHorsTeleOp.resetPose(alliance));
                Scheduler.schedule(cmds.reset());
                pose = localizer.pose();
                lastPose = null;            // no velocity across the reset jump
                velocityFilter.reset();
                poseSanity.reset();   // the driver has put the pose right: trust it again
                cameraSanity.reset();
                if (hiveLocalizer != null) hiveLocalizer.reset(MainHorsTeleOp.resetPose(alliance));
                else if (hive != null) hive.reset();   // and no camera correction on top of it
            }
            f.pose = pose;

            // ----- Turret: aims at our hive's cell plus the nudge; holds where it is with no usable pose -----
            // In the Regression TeleOp gamepad1's bumpers are the hood's.
            if (lbBtn.rose((gamepad1.left_bumper && !findingShots()) || gamepad2.left_bumper)) Scheduler.schedule(cmds.nudge(+1));
            if (rbBtn.rose((gamepad1.right_bumper && !findingShots()) || gamepad2.right_bumper)) Scheduler.schedule(cmds.nudge(-1));
            if (hoodLowerBtn.rose(gamepad1.left_bumper) && findingShots()) Scheduler.schedule(cmds.stepHoodServo(-1));
            if (hoodHigherBtn.rose(gamepad1.right_bumper) && findingShots()) Scheduler.schedule(cmds.stepHoodServo(+1));
            turretAim.update(robot, cmds, f);

            // ----- Shooter buttons: dpad down off / on (cancels a volley), the rpm trim (gamepad1's
            // alone, as on V1), the hood a step up (X, above, puts it back down), Y the volley -----
            if (dpadDownBtn.rose(gamepad1.dpad_down || gamepad2.dpad_down)) Scheduler.schedule(cmds.shooterOnOff());
            if (dpadLeftBtn.rose(gamepad1.dpad_left)) Scheduler.schedule(findingShots() ? cmds.stepRpm(-1) : cmds.trimRpm(-1));
            if (dpadRightBtn.rose(gamepad1.dpad_right)) Scheduler.schedule(findingShots() ? cmds.stepRpm(+1) : cmds.trimRpm(+1));
            if (dpadUpBtn.rose(gamepad1.dpad_up || gamepad2.dpad_up)) Scheduler.schedule(findingShots() ? cmds.savePoint(f.distanceIn, f.poseOk) : cmds.hoodUp());
            // The shot table (V2Constants.SHOT_TABLE_ENABLED): the hood and the full speed follow the
            // distance. In MANUAL, or with no pose, both sit at the table's default distance.
            double shotDistanceIn = cmds.manual || findingShots() || !f.turretPoseOk ? Double.NaN : f.distanceIn;
            if (findingShots()) robot.setHoodServo(cmds.hoodServoPos);
            else if (V2Constants.SHOT_TABLE_ENABLED) robot.setHoodDeg(!Double.isNaN(f.mapHoodDeg) ? f.mapHoodDeg : ShotTable.hoodDegAt(shotDistanceIn));
            else robot.setHood(cmds.hoodPos);
            // Y shoots only toward the hive. While something is turning the shooter there (the turret, or the
            // left trigger in MANUAL) the volley spins up and waits for it; else a Y facing away does nothing.
            checkFacing(robot, cmds, f);
            boolean turningToHive = !cmds.manual || ltHeld;
            cmds.aimAllowsShot = !f.facingAway && (!(cmds.manual && ltHeld) || f.aimed || Double.isNaN(f.aimErrorDeg));
            boolean yPressed = yBtn.rose(gamepad1.y || gamepad2.y);
            boolean refused = yPressed && !volley.running() && f.facingAway && !turningToHive;
            if (yPressed && !refused) Scheduler.schedule(cmds.volleyToggle());
            // Still (or by now) facing away as the gate would open: no shot.
            boolean stopped = volley.requestsGates() && f.facingAway;
            if (stopped) cmds.volley.cancel();
            if (refused || stopped) {
                f.facingAwayAtS = sincePlay.seconds();
                cues.facingAway();
            }

            // ----- Shooter fault: no feeding into a flywheel whose speed nobody can read -----
            boolean shooterFault = robot.shooter.encoderFault();
            f.shooterFault = shooterFault;
            cmds.shooterFault = shooterFault;   // the volley's ready, in Scheduler.execute() below
            cues.shooterFault(shooterFault);

            // ----- Intake / transfer / gate: B toggles the gate only (when GATE_TOGGLE_ON_B); the Y volley fires for its window -----
            // B's toggle is off unless V2Constants.GATE_TOGGLE_ON_B (the team, 2026-12-13) or in
            // practice, where it is always on (the team, 2026-12-29); turning it
            // off in Panels also shuts a gate B had left open.
            // In the Camera TeleOp B is the camera's.
            boolean gateOnB = (V2Constants.GATE_TOGGLE_ON_B || practice()) && !cameraAim();
            if (bBtn.rose(gamepad1.b || gamepad2.b) && gateOnB) Scheduler.schedule(cmds.gateToggle());
            if (!gateOnB) cmds.gateToggledOpen = false;
            boolean gateToggledOpen = cmds.gateToggledOpen;
            // The volley feeds (intake and transfer) while its gate is open; B moves the gate alone.
            boolean firing = volley.requestsGates() && !shooterFault;
            // B's gate stays shut on a shooter fault, unless the TEMPORARY override is on.
            boolean bGateOpen = gateToggledOpen && (!shooterFault || V2Constants.GATE_TOGGLE_IGNORES_SHOOTER_FAULT);
            // Outtake: gamepad1's left trigger, once held OUTTAKE_DELAY_S (at once in practice). In MANUAL it aims the
            // chassis instead. Gamepad2 has no outtake (its A did, until 2026-12-20).
            boolean ltOuttakeHeld = gamepad1.left_trigger > TRIGGER && !cmds.manual;
            if (ltOuttakeBtn.rose(ltOuttakeHeld)) ltOuttakeSinceS = sincePlay.seconds();
            boolean outtaking = ltOuttakeHeld && sincePlay.seconds() - ltOuttakeSinceS >= (practice() ? 0.0 : OUTTAKE_DELAY_S);
            boolean intaking = gamepad1.right_trigger > TRIGGER || gamepad2.right_trigger > TRIGGER;
            if (ltOuttakeHeld || intaking || firing || gateToggledOpen || sincePlay.seconds() >= V2Constants.BALL_PROBE_S) probeDone = true;
            boolean probing = !probeDone;
            f.gateToggledOpen = gateToggledOpen;
            f.firing = firing;
            f.bGateOpen = bGateOpen;
            f.probing = probing;
            if (outtaking) {
                robot.intake.outtake();
                robot.transfer.setPower(-V2Constants.TRANSFER_OUTTAKE_POWER);
            } else {
                boolean lastBall = firing && volley.feedingLastBall();
                robot.intake.setPower(lastBall ? VolleySequence.LAST_BALL_FEED : firing ? V2Constants.INTAKE_FEED_POWER
                        : intaking || probing ? IntakeController.INTAKE_POWER : 0.0);
                if (lastBall) robot.transfer.setPower(VolleySequence.LAST_BALL_FEED);
                else if (firing) robot.transfer.feed();
                // Collecting against the shut gate: eased off with 2 or 3 aboard. An open gate feeds in full.
                else robot.transfer.setPower(intaking && !bGateOpen ? robot.stack.transferCollectPower()
                        : intaking || probing ? V2Constants.TRANSFER_INTAKE_POWER : 0.0);
            }
            robot.gate.setClosed(!(firing || bGateOpen));
            // Pollen leave through an open gate when the volley feeds or the driver runs the intake.
            if (firing || (bGateOpen && intaking)) {
                robot.intakeFull.emptied();
                robot.stack.emptied();
                robot.pollenAboard.emptied();
            }

            // ----- Flower bar: gamepad1's A toggles; gamepad2's left trigger holds it down (both
            // require the bar: the later one wins) -----
            if (aBtn.rose(gamepad1.a)) Scheduler.schedule(cmds.flowerBarToggle());
            boolean gp2BarNow = gamepad2.left_trigger > TRIGGER;
            if (gp2Bar.changed(gp2BarNow)) Scheduler.schedule(V2Commands.flowerBar(robot, gp2BarNow));
            if (robot.flowerBar != null) robot.flowerBar.update();   // a Panels edit of the bar's positions moves it within a loop

            // ----- Shooter: spinning unless dpad down turned it off; full speed always (SHOOTER_ALWAYS_FULL),
            // else with pollen aboard or a volley -----
            // Practice: only for a shot (Y, or B's open gate), so it is not held at speed while collecting.
            boolean fullSpeed = V2Constants.SHOOTER_ALWAYS_FULL || firing || volley.running()
                    || (practice() ? bGateOpen : robot.pollenAboard.anyAboard() || robot.intakeFull.isFull());
            f.fullSpeed = fullSpeed;
            // A volley's later pollen get a little more speed (VolleySequence.boostRpm, a step a
            // pollen), so the 4th of a rapid fire is not short.
            // In practice the speed follows the distance in MANUAL too, while the position is good.
            double fullRpm = cmds.fullRpmAt(practice() && f.poseOk ? f.distanceIn : shotDistanceIn);
            if (practice() && V2Constants.SHOT_TABLE_ENABLED) f.regressionRpm = fullRpm;
            robot.shooter.setTargetRpm(fullSpeed ? fullRpm + volley.boostRpm()
                    : Math.min(V2Constants.SHOOTER_IDLE_RPM, fullRpm));
            robot.shooter.setShooterOn(!cmds.shooterOff);

            robot.lights.setFault(shooterFault || !poseOk);
            f.commandsMs = stageTimer.seconds() * 1000.0;
            stageTimer.reset();
            robot.updateMechanisms(false);
            f.mechanismsMs = stageTimer.seconds() * 1000.0;
            stageTimer.reset();
            // The commands' loop, AFTER the robot's update: the Y volley (cmds.volley) updates its
            // VolleySequence here with this loop's shooter, as volley.update did. The button
            // commands already acted when they were scheduled.
            Scheduler.execute();

            // ----- READY -----
            // In MANUAL the turret is locked forward, so ready is the shooter's alone (the driver aims).
            // A volley that started at speed stays READY through its fire window: its shots pull the
            // speed down and the boost steps the target up, and that is the volley working. One that
            // fired on the spin-up timeout, below speed, is not READY.
            boolean atSpeed = robot.shooter.isAtTarget() || volley.firedAtSpeed();
            boolean ready = fullSpeed && !shooterFault && !f.searching && !f.cellDown && (cmds.manual || (poseOk && f.reachable))
                    && atSpeed && robot.turret.isOnTarget();
            f.ready = ready;

            // ----- Cues (rumbles and lights) and the battery -----
            double matchS = sincePlay.seconds();
            cues.update(ready, robot.intakeFull.isFull(), volley.firedAtSpeed() && f.aimed, volley.running(),
                    shooterFault, poseOk, matchS);
            battery.update(robot.batteryVolts(), dt);
            f.matchS = matchS;
            f.leftS = EndgameAlerts.remainingS(matchS);

            f.cuesMs = stageTimer.seconds() * 1000.0;
            stageTimer.reset();

            // ----- The driver's screen (gamepad1 back shows the details) -----
            screen.update(gamepad1.back, f);

            f.telemetryMs = stageTimer.seconds() * 1000.0;
            stageTimer.reset();

            // ----- The match log: everything above, one frame per loop -----
            log.record(robot, cmds, f, sincePlay.seconds(), previousLoggingMs);
            previousLoggingMs = stageTimer.seconds() * 1000.0;
        }
    }

    /** Where the shooter points against the aim point: sets the frame's aimErrorDeg, facingAway and aimed. */
    /** Where a test puts the shot map's text on OpMode.blackboard; on the robot the file is assets/SHOT_MAP_ASSET. */
    public static final String SHOT_MAP_TEXT_KEY = "biohors.shotMapText";
    public static final String SHOT_MAP_ASSET = "shot-map.csv";
    private ShotMap shotMap;
    private boolean shotMapRead;

    /** The Shot Lab's table, read once, the first time SHOT_MAP_ENABLED asks: null if missing or broken. */
    private ShotMap shotMap() {
        if (shotMapRead) return shotMap;
        shotMapRead = true;
        Object text = blackboard.get(SHOT_MAP_TEXT_KEY);
        if (!(text instanceof String)) {
            try (java.io.InputStream in = hardwareMap.appContext.getAssets().open(SHOT_MAP_ASSET)) {
                java.io.ByteArrayOutputStream bytes = new java.io.ByteArrayOutputStream();
                byte[] buf = new byte[4096];
                for (int n; (n = in.read(buf)) > 0; ) bytes.write(buf, 0, n);
                text = new String(bytes.toByteArray(), java.nio.charset.StandardCharsets.UTF_8);
            } catch (Throwable e) {   // no file, no context (the sim): today's table
                text = null;
            }
        }
        shotMap = ShotMap.parseOrNull((String) text);
        return shotMap;
    }

    private static void checkFacing(BioHorsV2Robot robot, V2TeleOpCommands cmds, TeleopFrame f) {
        f.aimErrorDeg = Double.NaN;
        // A lost position (or one further out than any shot) cannot say where the hive is: Y then shoots.
        if (f.poseOk && !f.searching && f.distanceIn <= ShotTable.FARTHEST_SHOT_IN) {
            double[] target = f.mapAim != null ? f.mapAim : FieldTargets.shotAimPoint(f.alliance, f.cell);
            double toHiveDeg = TurretController.angleToTargetDeg(f.pose.x(), f.pose.y(), f.pose.heading(), target[0], target[1]);
            f.aimErrorDeg = Math.toDegrees(AimController.wrap(Math.toRadians(toHiveDeg - robot.turret.estimatedAngleDeg())));
        }
        double off = Math.abs(f.aimErrorDeg);   // NaN compares false below
        f.facingAway = V2Constants.Y_NEEDS_HIVE && off > V2Constants.Y_FACING_AWAY_DEG;
        // In turret mode the bumpers' nudge is the driver's own correction, so it counts as aimed.
        f.aimed = cmds.manual ? off <= V2Constants.Y_AIMED_DEG
                : !Double.isNaN(f.aimErrorDeg) && f.reachable && Math.abs(f.aimErrorDeg + f.nudgeDeg + f.trimDeg) <= V2Constants.Y_AIMED_DEG;
    }
}
