package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;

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
import org.firstinspires.ftc.teamcode.aim.PoseHandoff;
import org.firstinspires.ftc.teamcode.aim.PoseSanity;
import org.firstinspires.ftc.teamcode.commands.V2Commands;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.DriveController;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.IntakeCurrentSensor;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.StowNudge;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.utilities.EndgameAlerts;
import org.firstinspires.ftc.teamcode.utilities.LowBatteryWarning;
import org.firstinspires.ftc.teamcode.utilities.PreMatchCheck;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;

import java.util.List;
import java.util.Locale;

/**
 * V2 teleop: one pollen shooter on a turret. The turret aims, so the chassis does not have to.
 *
 * Controls, gamepad1 (the driver):
 *   Left stick ............ drive (forward / strafe); right stick X turns
 *   (always) .............. the turret tracks our hive's cell on this half of the field. With the robot
 *                           still it keeps its aim until that moves more than
 *                           V2Constants.TURRET_HOLD_DEG, so it does not creep with the pose estimate.
 *   Right / left bumper ... nudge the turret's aim RIGHT / LEFT by TURRET_NUDGE_STEP_DEG a press, up
 *                           to TURRET_NUDGE_MAX_DEG either way. The nudge stays until an X reset.
 *                           With no usable pose the turret holds its last aim and the bumpers
 *                           still offset it from there.
 *   B ..................... GATE toggle: opens the gate; B again closes it. The gate only: the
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
 *   Left trigger (hold) ... outtake: intake and transfer both run out. In MANUAL: V1's chassis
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
 * what gamepad1's do. A (hold) is outtake. Left trigger: the flower bar is DOWN while it is pulled
 * and STOWED when let go. Its dpad up raises the hood; its sticks and dpad left / right do nothing. Either driver's last
 * move wins.
 *
 * Shooter: off in INIT; from PLAY it idles at V2Constants.SHOOTER_IDLE_RPM (500), and runs at full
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
 * aim, intake / transfer / gate mix, shooter speed, lights and cues stay plain per-loop code: they
 * are continuous, and read each other in a fixed order.
 */
@Configurable
// No group: ungrouped OpModes are listed first on the Driver Station.
@TeleOp(name = "🐝 V2 TeleOp")
public class V2TeleOp extends LinearOpMode {

    private static final double TRIGGER = 0.3;
    private static final int LOOP_TIME_WINDOW = 50;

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
        try { runRobot(robot); }
        finally {
            try {
                Scheduler.reset();   // drops the commands without ending them: robot.stop() stops the motors
                robot.stop();
            }
            finally { RlogTelemetry.stop(); }
        }
    }

    private void runRobot(BioHorsV2Robot robot) {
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
        boolean initALast = gamepad1.a;
        while (opModeInInit()) {
            // Flower bar tuning on the bench: A switches between the stowed and the down position
            // (the bar goes there); dpad up moves it back / up, dpad down forward / lower. Lasts
            // until the robot app restarts; copy the numbers into V2Constants to keep them.
            if (robot.flowerBar != null) {
                if (gamepad1.a && !initALast) {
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
                robot.flowerBar.update();   // a Panels edit moves the bar at once
            }
            initALast = gamepad1.a;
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
        VolleySequence volley = cmds.volleySequence;
        ElapsedTime sincePlay = new ElapsedTime();
        // The match log (SolversScope / AdvantageScope): a file on the Control Hub, and live on
        // port 5800 while RlogTelemetry.LIVE_SERVER is on. Time base: seconds since PLAY.
        RlogTelemetry.start("V2TeleOp", sincePlay::seconds);
        double flywheelSpinRad = 0.0;   // the 3D model's flywheel angle, from the measured rpm
        ElapsedTime loopTimer = new ElapsedTime();
        MainHorsTeleOp.LoopTimes loopTimes = new MainHorsTeleOp.LoopTimes(LOOP_TIME_WINDOW);
        boolean firstLoop = true;
        ElapsedTime stageTimer = new ElapsedTime();
        double previousLoggingMs = 0.0;
        boolean probeDone = !V2Constants.BALL_PROBE_AT_PLAY;   // the PLAY check, once over, stays over
        boolean wasFull = false;
        boolean faultLast = false;
        boolean readyLast = false;
        boolean firedAtSpeedLast = false;
        ElapsedTime sinceReadyCue = new ElapsedTime();
        boolean readyCued = false;
        double lastAimDeg = 0.0; // the last aim from a good pose (forward until there is one)
        boolean aimHeld = false;   // lastAimDeg came from a good pose, so the still-robot hold may keep it
        double prevHeadingRad = Double.NaN;   // last loop's heading, for the still-robot hold's turn rate
        EndgameAlerts alerts = new EndgameAlerts();
        LowBatteryWarning battery = new LowBatteryWarning();
        ElapsedTime xHold = new ElapsedTime();
        // MANUAL mode (double-tap X, cmds.manual): the turret locked forward, gamepad1's left trigger
        // turns the whole chassis to the cell as V1 did (MainHorsTeleOp's hold-to-aim), instead of outtaking.
        double lastXTapS = Double.NEGATIVE_INFINITY;   // seconds since PLAY of the last lone X press
        AimController chassisAim = new AimController();
        boolean xArmed = false;
        // Presses start at the buttons' state at PLAY, so a button still held is not a press.
        V2TeleOpCommands.Press xBtn = new V2TeleOpCommands.Press(gamepad1.x || gamepad2.x);
        V2TeleOpCommands.Press lbBtn = new V2TeleOpCommands.Press(gamepad1.left_bumper || gamepad2.left_bumper);
        V2TeleOpCommands.Press rbBtn = new V2TeleOpCommands.Press(gamepad1.right_bumper || gamepad2.right_bumper);
        V2TeleOpCommands.Press bBtn = new V2TeleOpCommands.Press(gamepad1.b || gamepad2.b);
        V2TeleOpCommands.Press yBtn = new V2TeleOpCommands.Press(gamepad1.y || gamepad2.y);
        V2TeleOpCommands.Press dpadDownBtn = new V2TeleOpCommands.Press(gamepad1.dpad_down || gamepad2.dpad_down);
        V2TeleOpCommands.Press dpadLeftBtn = new V2TeleOpCommands.Press(gamepad1.dpad_left);
        V2TeleOpCommands.Press dpadRightBtn = new V2TeleOpCommands.Press(gamepad1.dpad_right);
        V2TeleOpCommands.Press dpadUpBtn = new V2TeleOpCommands.Press(gamepad1.dpad_up || gamepad2.dpad_up);
        robot.setHood(cmds.hoodPos);
        V2TeleOpCommands.Press aBtn = new V2TeleOpCommands.Press(gamepad1.a);
        V2TeleOpCommands.Press backBtn = new V2TeleOpCommands.Press(gamepad1.back);
        boolean showDetails = false;
        ElapsedTime sinceTelemetry = new ElapsedTime();
        boolean gp2BarLast = gamepad2.left_trigger > TRIGGER;

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();
            if (!firstLoop) loopTimes.record(dt * 1000.0);
            firstLoop = false;
            stageTimer.reset();
            RlogTelemetry.beginLoop();
            double logBeginMs = stageTimer.seconds() * 1000.0;
            stageTimer.reset();

            localizer.update();
            Pose pose = localizer.pose();
            boolean poseUsable = robot.pinpointReady() && Double.isFinite(pose.x()) && Double.isFinite(pose.y())
                    && Double.isFinite(pose.heading());
            poseSanity.checkOffField = V2Constants.POSE_CHECK_OFF_FIELD;   // live in Panels
            if (poseUsable) poseSanity.check(pose.x(), pose.y(), sincePlay.seconds());
            boolean poseOk = poseUsable && poseSanity.fault().isEmpty();
            // The turret may aim from a pose PoseSanity doubts, as long as the Pinpoint gives one.
            boolean turretPoseOk = poseOk || (V2Constants.TURRET_AIM_THROUGH_POSE_FAULT && poseUsable);
            if (turretPoseOk) cell = FieldTargets.cellForHalf(pose.y(), cell);
            // Floor distance from the turret pivot to the target cell's aim point, inches (NaN with no
            // finite pose): the telemetry's "Distance to cell" and the log's Shot/distanceIn.
            boolean poseFinite = Double.isFinite(pose.x()) && Double.isFinite(pose.y()) && Double.isFinite(pose.heading());
            double[] cellPoint = FieldTargets.cellAimPoint(alliance, cell);
            double distanceIn = poseFinite ? TurretController.distanceToTargetIn(pose.x(), pose.y(), pose.heading(),
                    cellPoint[0], cellPoint[1]) : Double.NaN;

            // ----- Field velocity for the moving-shot lead, as on V1: the Pinpoint's own, else the
            // pose change over the loop; smoothed and clamped. None usable: zero this loop. -----
            double rawVx = Double.NaN, rawVy = Double.NaN;
            if (poseOk) {
                Velocity pv = velocityOf(localizer);
                if (pv != null && Double.isFinite(pv.vx) && Double.isFinite(pv.vy)) {
                    rawVx = pv.vx;
                    rawVy = pv.vy;
                } else if (lastPose != null && dt > MIN_VELOCITY_DT_S && dt < MAX_VELOCITY_DT_S
                        && Double.isFinite(lastPose.x()) && Double.isFinite(lastPose.y())) {
                    rawVx = (pose.x() - lastPose.x()) / dt;
                    rawVy = (pose.y() - lastPose.y()) / dt;
                }
            }
            double[] velocity = velocityFilter.update(rawVx, rawVy);
            lastPose = pose;

            double localizationMs = stageTimer.seconds() * 1000.0;
            stageTimer.reset();

            // ----- Drive (gamepad1), capped while the flower bar is down -----
            boolean barDown = robot.flowerBar != null && robot.flowerBar.isDown();
            double scale = barDown ? Math.min(1.0, MainHorsTeleOp.BAR_DOWN_SPEED_CAP) : 1.0;
            // MANUAL + gamepad1 left trigger held + a usable pose: V1's chassis aim (MainHorsTeleOp),
            // turning the robot to face our hive's cell while the driver keeps the translation. With
            // a bad pose the trigger does nothing and the driver turns by hand.
            boolean ltHeld = gamepad1.left_trigger > TRIGGER;
            boolean chassisAiming = cmds.manual && ltHeld && poseOk;
            if (chassisAiming) {
                double[] target = FieldTargets.cellAimPoint(alliance, cell);
                double[] aimPoint = AimController.leadAimPoint(pose.x(), pose.y(), velocity[0], velocity[1],
                        target[0], target[1], V2Constants.BALL_GROUND_SPEED_IN_PER_S);
                double yaw = chassisAim.yawCommand(pose.x(), pose.y(), pose.heading(), velocity[0], velocity[1],
                        aimPoint[0], aimPoint[1]);
                // As V1: yaw has priority, translation gets only the headroom the aim yaw leaves.
                double a = DriveController.shapeTranslation(-gamepad1.left_stick_y) * scale;
                double l = DriveController.shapeTranslation(gamepad1.left_stick_x) * scale;
                double room = 1.0 - Math.abs(yaw);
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
            }

            // ----- Turret: aims at our hive's cell plus the nudge; holds where it is with no usable pose -----
            if (lbBtn.rose(gamepad1.left_bumper || gamepad2.left_bumper)) Scheduler.schedule(cmds.nudge(+1));
            if (rbBtn.rose(gamepad1.right_bumper || gamepad2.right_bumper)) Scheduler.schedule(cmds.nudge(-1));
            double nudgeDeg = cmds.nudgeDeg;
            boolean reachable = true;
            double leadDeg = 0.0;   // how far the moving-shot lead turns the turret, + = left
            if (cmds.manual) {
                // MANUAL: locked forward, no tracking, no nudge, no lead.
                robot.turret.setAngleDeg(0.0);
            } else if (cmds.turretResetHolding()) {
                robot.turret.setAngleDeg(0.0);
                lastAimDeg = 0.0;
                aimHeld = false;
            } else if (!turretPoseOk) {
                // No usable pose (or a PoseSanity fault with TURRET_AIM_THROUGH_POSE_FAULT off): the
                // turret holds its last aim, and the bumpers still offset it from there.
                reachable = robot.turret.setAngleDeg(lastAimDeg + nudgeDeg);
            } else {
                // Shooting on the move: aim where the cell will be relative to the ball, i.e. ahead
                // of the robot's motion by the flight time. Zero lead while the ball speed is unset.
                double[] target = FieldTargets.cellAimPoint(alliance, cell);
                double[] aim = AimController.leadAimPoint(pose.x(), pose.y(), velocity[0], velocity[1],
                        target[0], target[1], V2Constants.BALL_GROUND_SPEED_IN_PER_S);
                double aimDeg = TurretController.angleToTargetDeg(pose.x(), pose.y(), pose.heading(), aim[0], aim[1]);
                leadDeg = Math.toDegrees(AimController.wrap(Math.toRadians(aimDeg - TurretController.angleToTargetDeg(
                        pose.x(), pose.y(), pose.heading(), target[0], target[1]))));
                // Still robot: keep the last aim unless the new one is more than TURRET_HOLD_DEG away,
                // so the turret does not creep with the pose estimate when nothing is moving.
                double turnDegPerS = Double.isNaN(prevHeadingRad) || dt <= 0 ? Double.POSITIVE_INFINITY
                        : Math.abs(Math.toDegrees(AimController.wrap(pose.heading() - prevHeadingRad))) / dt;
                boolean still = Math.hypot(velocity[0], velocity[1]) < V2Constants.TURRET_HOLD_MAX_SPEED_IN_PER_S
                        && turnDegPerS < V2Constants.TURRET_HOLD_MAX_TURN_DEG_PER_S;
                if (still && aimHeld && Math.abs(aimDeg - lastAimDeg) < V2Constants.TURRET_HOLD_DEG) aimDeg = lastAimDeg;
                lastAimDeg = aimDeg;
                aimHeld = true;
                reachable = robot.turret.setAngleDeg(aimDeg + nudgeDeg);
            }

            prevHeadingRad = turretPoseOk ? pose.heading() : Double.NaN;

            // ----- Shooter buttons: dpad down off / on (cancels a volley), the rpm trim (gamepad1's
            // alone, as on V1), the hood a step up (X, above, puts it back down), Y the volley -----
            if (dpadDownBtn.rose(gamepad1.dpad_down || gamepad2.dpad_down)) Scheduler.schedule(cmds.shooterOnOff());
            if (dpadLeftBtn.rose(gamepad1.dpad_left)) Scheduler.schedule(cmds.trimRpm(-1));
            if (dpadRightBtn.rose(gamepad1.dpad_right)) Scheduler.schedule(cmds.trimRpm(+1));
            if (dpadUpBtn.rose(gamepad1.dpad_up || gamepad2.dpad_up)) Scheduler.schedule(cmds.hoodUp());
            robot.setHood(cmds.hoodPos);
            if (yBtn.rose(gamepad1.y || gamepad2.y)) Scheduler.schedule(cmds.volleyToggle());

            // ----- Shooter fault: no feeding into a flywheel whose speed nobody can read -----
            boolean shooterFault = robot.shooter.encoderFault();
            cmds.shooterFault = shooterFault;   // the volley's ready, in Scheduler.execute() below
            if (shooterFault && !faultLast) {
                gamepad1.rumble(1.0, 0.0, 1000);   // left side only: unlike every other cue
                gamepad2.rumble(1.0, 0.0, 1000);
            }
            faultLast = shooterFault;

            // ----- Intake / transfer / gate: B toggles the gate only (when GATE_TOGGLE_ON_B); the Y volley fires for its window -----
            // B's toggle is off unless V2Constants.GATE_TOGGLE_ON_B (the team, 2026-12-13); turning it
            // off in Panels also shuts a gate B had left open.
            if (bBtn.rose(gamepad1.b || gamepad2.b) && V2Constants.GATE_TOGGLE_ON_B) Scheduler.schedule(cmds.gateToggle());
            if (!V2Constants.GATE_TOGGLE_ON_B) cmds.gateToggledOpen = false;
            boolean gateToggledOpen = cmds.gateToggledOpen;
            // The volley feeds (intake and transfer) while its gate is open; B moves the gate alone.
            boolean firing = volley.requestsGates() && !shooterFault;
            // B's gate stays shut on a shooter fault, unless the TEMPORARY override is on.
            boolean bGateOpen = gateToggledOpen && (!shooterFault || V2Constants.GATE_TOGGLE_IGNORES_SHOOTER_FAULT);
            // In MANUAL gamepad1's left trigger aims the chassis instead; gamepad2's A still outtakes.
            boolean outtaking = (gamepad1.left_trigger > TRIGGER && !cmds.manual) || gamepad2.a;
            boolean intaking = gamepad1.right_trigger > TRIGGER || gamepad2.right_trigger > TRIGGER;
            if (outtaking || intaking || firing || gateToggledOpen || sincePlay.seconds() >= V2Constants.BALL_PROBE_S) probeDone = true;
            boolean probing = !probeDone;
            if (outtaking) {
                robot.intake.outtake();
                robot.transfer.setPower(-V2Constants.TRANSFER_FEED_POWER);
            } else {
                robot.intake.setPower(firing ? V2Constants.INTAKE_FEED_POWER
                        : intaking || probing ? IntakeController.INTAKE_POWER : 0.0);
                if (firing) robot.transfer.feed();
                else robot.transfer.setPower(intaking || probing ? V2Constants.TRANSFER_INTAKE_POWER : 0.0);
            }
            robot.gate.setClosed(!(firing || bGateOpen));
            // Pollen leave through an open gate when the volley feeds or the driver runs the intake.
            if (firing || (bGateOpen && intaking)) {
                robot.intakeFull.emptied();
                robot.pollenAboard.emptied();
            }

            // ----- Flower bar: gamepad1's A toggles; gamepad2's left trigger holds it down (both
            // require the bar: the later one wins) -----
            if (aBtn.rose(gamepad1.a)) Scheduler.schedule(cmds.flowerBarToggle());
            boolean gp2BarNow = gamepad2.left_trigger > TRIGGER;
            if (gp2BarNow != gp2BarLast) Scheduler.schedule(V2Commands.flowerBar(robot, gp2BarNow));
            gp2BarLast = gp2BarNow;
            if (robot.flowerBar != null) robot.flowerBar.update();   // a Panels edit of the bar's positions moves it within a loop

            // ----- Shooter: spinning unless dpad down turned it off; full speed always (SHOOTER_ALWAYS_FULL),
            // else with pollen aboard or a volley -----
            boolean fullSpeed = V2Constants.SHOOTER_ALWAYS_FULL || firing || volley.running()
                    || robot.pollenAboard.anyAboard() || robot.intakeFull.isFull();
            // A volley's later pollen get a little more speed (VolleySequence.boostRpm, a step a
            // pollen), so the 4th of a rapid fire is not short.
            robot.shooter.setTargetRpm(fullSpeed ? cmds.fullRpm + volley.boostRpm()
                    : Math.min(V2Constants.SHOOTER_IDLE_RPM, cmds.fullRpm));
            robot.shooter.setShooterOn(!cmds.shooterOff);

            robot.lights.setFault(shooterFault || !poseOk);
            double commandsMs = stageTimer.seconds() * 1000.0;
            stageTimer.reset();
            robot.updateMechanisms(false);
            double mechanismsMs = stageTimer.seconds() * 1000.0;
            stageTimer.reset();
            // The commands' loop, AFTER the robot's update: the Y volley (cmds.volley) updates its
            // VolleySequence here with this loop's shooter, as volley.update did. The button
            // commands already acted when they were scheduled.
            Scheduler.execute();

            // ----- READY cue: a short rumble as the shot becomes ready -----
            // In MANUAL the turret is locked forward, so ready is the shooter's alone (the driver aims).
            // A volley that started at speed stays READY through its fire window: its shots pull the
            // speed down and the boost steps the target up, and that is the volley working. One that
            // fired on the spin-up timeout, below speed, is not READY.
            boolean atSpeed = robot.shooter.isAtTarget() || volley.firedAtSpeed();
            boolean ready = fullSpeed && !shooterFault && (cmds.manual || (poseOk && reachable))
                    && atSpeed && robot.turret.isOnTarget();
            if (ready && !readyLast && (!readyCued || sinceReadyCue.seconds() >= READY_CUE_COOLDOWN_S)) {
                gamepad1.rumble(200);
                gamepad2.rumble(200);
                sinceReadyCue.reset();
                readyCued = true;
            }
            readyLast = ready;

            boolean full = robot.intakeFull.isFull();
            if (full && !wasFull) {
                gamepad1.rumble(300);
                gamepad2.rumble(300);
            }
            wasFull = full;

            // ----- Match cues and the battery -----
            EndgameAlerts.Cue cue = alerts.update(sincePlay.seconds());
            if (cue == EndgameAlerts.Cue.ENDGAME) {   // rumbles only; the lights blink in the last 10 s
                gamepad1.rumbleBlips(3);
                gamepad2.rumbleBlips(3);
            } else if (cue == EndgameAlerts.Cue.FINAL_WARNING) {
                gamepad1.rumble(800);
                gamepad2.rumble(800);
            }
            // The light: steady green only when READY with four pollen aboard (the team, 2026-12-14),
            // and a volley that fired at speed blinks green twice, then purple (it empties the hopper).
            boolean firedAtSpeedNow = volley.firedAtSpeed();
            if (firedAtSpeedNow && !firedAtSpeedLast) robot.lights.showShotBlink();
            firedAtSpeedLast = firedAtSpeedNow;
            boolean greenReady = ready && full && !volley.running();
            robot.lights.updateTeleop(greenReady, shooterFault, !poseOk, EndgameAlerts.remainingS(sincePlay.seconds()));
            battery.update(robot.batteryVolts(), dt);
            double leftS = EndgameAlerts.remainingS(sincePlay.seconds());

            double cuesMs = stageTimer.seconds() * 1000.0;
            stageTimer.reset();

            // ----- Telemetry: the driver's screen (gamepad1 back shows the details), built every
            // TELEMETRY_PERIOD_S, not every loop: the Driver Station only shows a new screen every
            // 250 ms, so building one every loop costs loop time for nothing. Everything is in the log.
            if (backBtn.rose(gamepad1.back)) showDetails = !showDetails;
            if (sinceTelemetry.seconds() >= TELEMETRY_PERIOD_S - 1e-9) {
            sinceTelemetry.reset();
            if (cmds.manual) {
                telemetry.addLine("========  MANUAL (turret locked forward)  ========");
                telemetry.addLine(!ltHeld ? "  hold left trigger: the chassis faces the cell; double-tap X: turret mode"
                        : poseOk ? "  auto-aim: turning to the cell"
                        : "  auto-aim off: bad pose (" + poseProblem(robot, poseUsable, poseSanity) + "), aim by hand");
            }
            String shot = shooterFault ? "SHOOTER FAULT: its encoder is not reading, no firing (check the encoder cable)"
                    : cmds.shooterOff ? "shooter OFF (dpad down to turn it on)"
                    : cmds.manual ? (ready ? "READY (manual: aim by chassis)" : fullSpeed ? "spinning up (manual)" : "idle (manual)")
                    : !poseOk ? (turretPoseOk ? "POSE SUSPECT: turret still aiming from it, no READY ("
                            : "POSE INVALID: turret holding (") + poseProblem(robot, poseUsable, poseSanity) + ")"
                    : !reachable ? "OUT OF TURRET RANGE: turn the robot"
                    : ready ? "READY" : fullSpeed ? "spinning up / turning" : "idle (no pollen)";
            if (leftS <= EndgameAlerts.ENDGAME_S) {
                shot += String.format(Locale.ROOT, " | ENDGAME %.0f s", Math.max(0.0, Math.ceil(leftS)));
            }
            if (barDown) shot += " | BAR DOWN: slow";
            if (loopTimes.hasSample() && loopTimes.averageMs() > MainHorsTeleOp.SLOW_LOOP_MS) {
                shot += String.format(Locale.ROOT, " | SLOW LOOP %.0f ms", loopTimes.averageMs());
            }
            if (battery.low()) shot += String.format(Locale.ROOT, " | LOW BATTERY %.1f V", battery.volts());
            telemetry.addData("Shot", shot);

            Boolean aboard = robot.pollenAboard.loaded();
            telemetry.addData("Pollen", "%s%s", robot.intakeFull.isFull() ? "FULL (4)"
                    : aboard == null ? "not known yet (run the intake)" : aboard ? "some aboard" : "none",
                    probing ? ", checking" : "");
            telemetry.addData("Shooter", "%.0f / %.0f rpm", robot.shooter.getCurrentRpm(), robot.shooter.getTargetRpm());
            // For the team's distance -> rpm table: from the turret pivot to the target cell's aim point.
            telemetry.addData("Distance", Double.isNaN(distanceIn) ? "no pose"
                    : String.format(Locale.ROOT, "%.1f in (%s %s)", distanceIn, alliance, cell));
            telemetry.addData("Turret", "%+.0f deg%s", robot.turret.estimatedAngleDeg(),
                    nudgeDeg == 0.0 ? "" : String.format(Locale.ROOT, "  (nudged %+.0f)", nudgeDeg));
            String gate = firing ? "OPEN (Y volley)"
                    : bGateOpen ? (shooterFault ? "OPEN (B, shooter fault ignored)" : "OPEN (B)")
                    : shooterFault && (gateToggledOpen || volley.running()) ? "SHUT (shooter fault)"
                    : volley.running() ? "Y volley: spinning up" : "closed";
            if (V2Constants.HOOD_ENABLED) {      // a fitted hood is the driver's to move
                telemetry.addData("Hood", robot.hood == null ? "none in the config" : String.format(Locale.ROOT,
                        "%.2f (dpad up = higher, X = back down)", cmds.hoodPos));
            }
            // Problems show on the driver's screen whatever the view.
            if (showDetails || !gate.equals("closed")) telemetry.addData("Gate", gate);
            if (robot.flowerBar == null) telemetry.addData("Flower bar", "MISSING: " + robot.flowerBarMissing);
            if (!showDetails && !RlogTelemetry.isRunning() && RlogTelemetry.lastError() != null) {   // details shows its own Log line
                telemetry.addData("Log", "OFF: " + RlogTelemetry.lastError());
            }

            if (showDetails) {
                telemetry.addLine("---- details (back: hide) ----");
                if (!V2Constants.HOOD_ENABLED) telemetry.addData("Hood", "off (removed, V2Constants.HOOD_ENABLED)");
                if (robot.flowerBar != null) telemetry.addData("Flower bar", robot.flowerBar.position().name());
                telemetry.addData("Intake amps", "%.2f (full at %.2f)", robot.intakeFull.amps(),
                        IntakeCurrentSensor.thresholdAmps());
                telemetry.addData("Transfer speed", "%.2f of empty (loaded under %.2f)",
                        robot.pollenAboard.speedFraction(), V2Constants.TRANSFER_LOADED_SPEED_FRACTION);
                telemetry.addData("Turret cmd", "%.1f deg (est %.1f)", robot.turret.commandDeg(),
                        robot.turret.estimatedAngleDeg());
                telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg%s", pose.x(), pose.y(),
                        Math.toDegrees(pose.heading()), poseOk ? "" : "  INVALID");
                telemetry.addData("Pinpoint", robot.pinpointStatusText());
                telemetry.addData("Loop", loopTimes.hasSample()
                        ? String.format(Locale.ROOT, "%.0f ms (avg %.0f, max %.0f)", loopTimes.lastMs(),
                                loopTimes.averageMs(), loopTimes.peakMs())
                        : "-- ms");
                telemetry.addData("Log", RlogTelemetry.isRunning()
                        ? (RlogTelemetry.LIVE_SERVER ? "recording, live on port 5800" : "recording (live off)")
                        : RlogTelemetry.lastError() != null ? "OFF: " + RlogTelemetry.lastError() : "off");
            } else {
                telemetry.addLine("(back: details)");
            }
            telemetry.update();
            }

            double telemetryMs = stageTimer.seconds() * 1000.0;
            stageTimer.reset();

            // ----- The match log: everything above, one frame per loop -----
            flywheelSpinRad += robot.shooter.getCurrentRpm() / 60.0 * 2.0 * Math.PI * dt;
            flywheelSpinRad %= 2.0 * Math.PI;
            RlogTelemetry.recordPose(pose.x(), pose.y(), pose.heading());
            RlogTelemetry.recordV2(robot, flywheelSpinRad);
            RlogTelemetry.record("Drive/vxInPerS", velocity[0]);
            RlogTelemetry.record("Drive/vyInPerS", velocity[1]);
            RlogTelemetry.record("Drive/poseOk", poseOk);
            RlogTelemetry.record("Turret/leadDeg", leadDeg);
            RlogTelemetry.record("Shot/distanceIn", distanceIn);
            RlogTelemetry.record("Turret/nudgeDeg", nudgeDeg);
            RlogTelemetry.record("Teleop/manual", cmds.manual);
            RlogTelemetry.record("Shooter/fullSpeed", fullSpeed);
            RlogTelemetry.record("Shooter/volleyBoostRpm", volley.boostRpm());
            RlogTelemetry.record("Shot/ready", ready);
            RlogTelemetry.record("Shot/cell", alliance + " " + cell);
            RlogTelemetry.record("Robot/loopMs", dt * 1000.0);
            RlogTelemetry.record("Match/timeS", sincePlay.seconds());
            RlogTelemetry.record("Loop/logBeginMs", logBeginMs);
            RlogTelemetry.record("Loop/localizationMs", localizationMs);
            RlogTelemetry.record("Loop/commandsMs", commandsMs);
            RlogTelemetry.record("Loop/mechanismsMs", mechanismsMs);
            RlogTelemetry.record("Loop/cuesMs", cuesMs);
            RlogTelemetry.record("Loop/telemetryMs", telemetryMs);
            RlogTelemetry.record("Loop/previousLoggingMs", previousLoggingMs);
            RlogTelemetry.endLoop();
            previousLoggingMs = stageTimer.seconds() * 1000.0;
        }
    }

    /** Why the pose is not used, in words for the Shot line. */
    private static String poseProblem(BioHorsV2Robot robot, boolean usable, PoseSanity sanity) {
        if (!robot.pinpointReady()) return "Pinpoint " + robot.pinpointStatusText();
        if (!usable) return "the pose is not a number";
        return sanity.fault() + ": hold X at the reset spot";
    }
}
