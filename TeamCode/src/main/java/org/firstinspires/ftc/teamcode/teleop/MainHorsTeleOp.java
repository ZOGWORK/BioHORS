package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;

import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

import org.firstinspires.ftc.teamcode.aim.AimController;
import org.firstinspires.ftc.teamcode.aim.AimVelocityFilter;
import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.DistanceSpeedTable;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.FireGate;
import org.firstinspires.ftc.teamcode.aim.PoseHandoff;
import org.firstinspires.ftc.teamcode.aim.PoseSanity;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.BioHorsRobot;
import org.firstinspires.ftc.teamcode.subsystems.DriveController;
import org.firstinspires.ftc.teamcode.subsystems.FlowerBarController;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.ShooterController;
import org.firstinspires.ftc.teamcode.utilities.EndgameAlerts;
import org.firstinspires.ftc.teamcode.utilities.LowBatteryWarning;
import org.firstinspires.ftc.teamcode.utilities.PreMatchCheck;

/**
 * The MainHORS teleop: the MainHORS control scheme on this robot, plus odometry aim.
 *
 * Controls (gamepad1; gamepad2 mirrors the mechanism buttons, except the rpm trim):
 *   Left stick ............ drive (forward / strafe)
 *   Right stick X ......... turn (overridden while aiming)
 *   Left trigger (hold) ... AIM: turn the robot to face our hive's cell on this half of the field,
 *                           and spin both shooters up (see "Spin-up while aiming" below)
 *   Right bumper (hold) ... slow mode (0.45x). While aiming: nudge the aim RIGHT one step instead
 *   Right trigger ......... intake in (a stalled intake reverses briefly on its own: IntakeJamGuard)
 *   Y ..................... VOLLEY (VolleySequence): spin both shooters up, then request both gates for
 *                           a timed window, then let go. Y again cancels. See "Y volley" below.
 *   Dpad down ............. toggle both shooters on/off (each at its own target), for spinning
 *                           without aiming
 *   Dpad left / right ..... BOTH shooters' target RPM - / +, the same step each
 *                           (MechanismConstants.SHOOTER_TRIM_STEP_RPM). Gamepad1 only: gamepad2's
 *                           dpad left / right do nothing (the team, 2026-11-06)
 *   Left bumper ........... while aiming, nudges the aim LEFT one step. Nothing otherwise.
 *                           The nudge (AIM_NUDGE_STEP_RAD a press, up to AIM_NUDGE_MAX_RAD) stays
 *                           until an X reset; the Pose line shows it.
 *   B ..................... toggle both gates open / closed. No pose or aim check: the driver decides.
 *   A (hold) .............. OUTTAKE: both intake motors run out at IntakeController.OUTTAKE_POWER.
 *                           Wins over right trigger; locked out while the Y volley runs.
 *   X (hold) .............. RESET the pose: push the robot into the alliance's corner beyond the
 *                           loading zone (RED: north-west), back flat on the side wall and its side
 *                           flat on the end wall, intake facing the field, and HOLD X for RESET_HOLD_S: the pose becomes RESET_X/Y/HEADING (mirrored for
 *                           BLUE), wiping the Pinpoint's drift, and the pad rumbles. A tap does
 *                           nothing: the reset also tells PoseSanity to trust the pose again, so a
 *                           fat-fingered press mid-field would aim on a wrong pose unchecked.
 *   Dpad up (gamepad1) .... toggle the flower bar: DOWN (collect from a flower) / UP. It starts
 *                           STOWED (FLOWER_BAR_START); the first press puts it down. While
 *                           it is DOWN the drive is capped at BAR_DOWN_SPEED_CAP (the Fire line
 *                           says BAR DOWN: slow). Optional
 *                           (BAR_AUTO_STOW_ENABLED, off): a sustained full-stick sprint stows it.
 *   Left trigger (gamepad2) gamepad2's only flower bar control: pulling it puts the bar DOWN,
 *                           letting go stows it. Gamepad2's dpad up does nothing (the team, 2026-11-06).

 *
 * Before PLAY: dpad left = RED, dpad right = BLUE. If an auto ran first, its alliance and last
 * pose are picked up from the blackboard.
 *
 * Aim uses the Pinpoint pose and the hive's fixed field coordinates; there is no camera. The
 * target cell follows the robot's half of the field (north cell when y > 0, south when y < 0),
 * because a launch only scores from the up cell's own quarter. If the
 * Pinpoint is not READY or the pose is not a number, aiming falls back to manual turn and
 * telemetry warns. Drive and strafe stay with the driver while aiming.
 *
 * Shoot while moving:
 *   - Each shooter's target rpm is its distance-to-rpm table (MechanismConstants; one flat point at
 *     the fixed target until measured) plus that shooter's trim. Pose invalid: the fixed target
 *     plus trim.
 *   - The aim leads the shot: it turns to a point shifted against the robot's velocity by the
 *     ball's flight time (AimController.leadAimPoint). The ball speed is unset, so lead is zero.
 *   - The aim's velocity is the Pinpoint's own, smoothed (AimVelocityFilter); the pose change per
 *     loop is the backup. No usable velocity: zero, so aim runs on its P term alone.
 *   - B opens both gates; B again closes them. Nothing else opens or closes them for B (no pose,
 *     aim or speed check). The Fire line still says READY when the aim and speed are right, or
 *     what is not, so the driver can choose when to press.
 *
 * Spin-up while aiming:
 *   - Holding aim with a usable pose switches both shooters on, without dpad down. Letting go
 *     switches them off again, unless dpad down has them on.
 *   - While B has the gates open, the aim's spin-up holds even with the trigger released, so the
 *     flywheels do not stop under open gates.
 *   - With the pose invalid, aiming does not spin up.
 *
 * Y volley (MAINHORS26's intake auto sequence, on this robot):
 *   - Y while idle: both shooters on; once every healthy shooter is at speed, or after
 *     VolleySequence.SPINUP_TIMEOUT_S if they never get there, both gates open and the intake feeds
 *     at INTAKE_POWER for VolleySequence.FIRE_WINDOW_S, then the gates close and the intake stops.
 *   - No pose or aim check (like B); limp mode still keeps a faulted shooter's gate shut. It does
 *     not aim: hold left trigger to aim.
 *   - While it runs: B is ignored and the manual intake is locked out. Y again cancels at once.
 *   - At the end the shooters go back to what dpad down / aim had them doing, and gates B opened
 *     stay open. The Fire line says Y SEQ while it runs.
 *
 * Intake jam: while right trigger pulls in, an intake that stalls (both encoders far below a full
 * robot's speed) runs outward for a moment, then pulls in again. The Fire line says INTAKE JAM.
 * After MechanismConstants.INTAKE_JAM_GIVE_UP_REVERSES reverses that do not clear it, the intake
 * stops and the Fire line says INTAKE JAMMED: clear by hand, until the trigger is released.
 *
 * Limp mode: once a shooter's encoder fault latches (ShooterController.encoderFault: no speed
 * reading, or reading backwards) its gate stays CLOSED for the rest of the teleop and the interlock
 * leaves it out, so the healthy shooter fires alone. A long one-sided rumble when it latches, and
 * the Fire line says POLLEN FAULT: nectar only (or the other way round). No pollen is ever fed
 * into a flywheel whose speed nobody can read.
 *
 * Match cues: three short rumbles as the endgame starts and one long one FINAL_WARNING_S before
 * the end (EndgameAlerts, timed from PLAY); through the endgame the Fire line counts down
 * (ENDGAME n s). The Fire line adds LOW BATTERY while the battery has
 * stayed under LowBatteryWarning.LOW_V for a second.
 *
 * More cues and guards:
 *   - Idle (OFF by default, MechanismConstants.SHOOTER_IDLE_ENABLED): when switched on, with
 *     neither dpad down nor aim asking for them, both flywheels turn at
 *     MechanismConstants.SHOOTER_IDLE_RPM (the display says IDLE), so a spin-up starts part way.
 *     Idle counts as OFF on the Fire line's READY.
 *   - A pose off the field or one that jumped further than the robot can drive in a loop is
 *     INVALID (aim off) until X resets it (aim/PoseSanity).
 *   - SLOW LOOP on the Fire line when the average loop is over SLOW_LOOP_MS.
 *   - The rpm trims carry over to the next teleop (the blackboard); back during INIT clears them.
 *   - INIT shows a pre-match check (utilities/PreMatchCheck).
 *
 * Shooters start OFF (and stay off until asked, while idle is off) and gates CLOSED. Tuning values are placeholders (MechanismConstants,
 * AimController).
 */
// Hidden from the Driver Station: written for the V1 robot (V1 hardware names), it cannot run on V2.
@Disabled
@TeleOp(name = "MainHORS TeleOp", group = "Linear OpMode")
@Configurable
public class MainHorsTeleOp extends LinearOpMode {

    private static final double NORMAL_DRIVE_SCALE = 1.0;
    private static final double SLOW_DRIVE_SCALE = 0.45;
    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double RUMBLE_COOLDOWN_S = 1.2;
    /** Drive speed scale ceiling while the flower bar is DOWN (not SHOOTING), so a sprint bar-down
     *  into a hive wall or the field border hits softer. 1.0 turns the cap off. Slow mode below it
     *  still applies. PLACEHOLDER: the team sets it on feel. */
    public static double BAR_DOWN_SPEED_CAP = 0.6;
    /** The aggressive version, OFF by default: with the bar DOWN, holding the left stick past
     *  BAR_AUTO_STOW_STICK (out of 1) for BAR_AUTO_STOW_S stows the bar. Never while slow mode is
     *  held. Team call on feel; the cap applies either way. */
    public static boolean BAR_AUTO_STOW_ENABLED = false;
    public static double BAR_AUTO_STOW_STICK = 0.9;    // SET BY HAND
    public static double BAR_AUTO_STOW_S = 0.3;        // SET BY HAND
    /** How long the Fire line says the bar was auto-stowed, seconds. SET BY HAND. */
    private static final double AUTO_STOWED_SHOWN_S = 1.5;

    // Where the robot is assumed to start when no auto ran before this teleop. RED values; BLUE
    // is the point mirror. The auto's `park` waypoint, where AUTO ends: by the west wall next to
    // the loading zone, the intake facing the field. Not measured on a real field.
    public static double DEFAULT_START_X_IN = -61.5;   // SET BY HAND (= waypoints.json park): the back 1.37 in off the CAD west wall
    public static double DEFAULT_START_Y_IN = 49.0;    // SET BY HAND (the team, 2026-10-30; = waypoints.json park). NEEDS MEASUREMENT
    public static double DEFAULT_START_HEADING_RAD = 0.0; // the intake facing the field (east), back to the west wall

    // Where X resets the pose to (RED; BLUE is the point mirror): the robot pushed into the
    // north-west corner, back flat against the west wall and left side flat against the north
    // wall, the intake facing the field (east). Two walls fix x, y and the heading; nothing is by eye.
    public static double RESET_X_IN = -62.87;          // MEASURED FROM CAD: FIRST's CAD west wall -70.674 + the back's 7.8
    public static double RESET_Y_IN = 61.75;           // MEASURED FROM CAD: FIRST's CAD north wall 70.674 - half the 17.84 width
    public static double RESET_HEADING_RAD = 0.0;      // square to the west wall, facing the field

    // Smoothing of the aim velocity (AimVelocityFilter): 1 = raw, smaller = smoother but laggier.
    // PLACEHOLDER: NEEDS MEASUREMENT (raise it if the aim lags a strafe, lower it if it twitches).
    public static double AIM_VELOCITY_ALPHA = 0.5;
    // The pose change gives a velocity only across a loop this long, seconds (the existing guard).
    private static final double MIN_VELOCITY_DT_S = 1e-4;
    private static final double MAX_VELOCITY_DT_S = 0.25;
    // The Loop line's average covers this many loops (about 1 s at the 20 ms sim tick). SET BY HAND.
    private static final int LOOP_TIME_WINDOW = 50;
    /** Average loop time above which the Fire line says SLOW LOOP, ms. SET BY HAND: twice the 20 ms
     *  an FTC loop is written for; aim and the shooter loops degrade past it. */
    public static double SLOW_LOOP_MS = 40.0;
    /** One bumper press while aiming turns the aim this much, radians (left bumper CCW / left,
     *  right bumper CW / right). SET BY HAND. */
    public static double AIM_NUDGE_STEP_RAD = Math.toRadians(1.0);
    /** The nudge never goes past this either way, radians. SET BY HAND. */
    public static double AIM_NUDGE_MAX_RAD = Math.toRadians(10.0);
    /** How long X must be held to reset the pose, seconds. SET BY HAND. */
    public static double RESET_HOLD_S = 0.5;
    // Where the trims are kept between OpModes.
    static final String KEY_POLLEN_TRIM = "biohors.pollenTrimRpm";
    static final String KEY_NECTAR_TRIM = "biohors.nectarTrimRpm";

    private BioHorsRobot robot;
    private Localizer localizer;
    private final AimController aim = new AimController();
    private final VolleySequence volley = new VolleySequence();

    private Alliance alliance = Alliance.RED;
    private FieldTargets.Cell targetCell = FieldTargets.upCellAtKickoff(Alliance.RED);
    private boolean poseFromAuto = false;

    private DistanceSpeedTable pollenSpeedTable;
    private DistanceSpeedTable nectarSpeedTable;
    private double pollenTrimRpm = 0.0;
    private double nectarTrimRpm = 0.0;
    private boolean gatesRequested = false;
    // Shooters on from dpad down (stays until pressed again), and on from aiming (see the class doc).
    private boolean shootersToggledOn = false;
    private boolean aimSpinUp = false;
    private boolean shootersFiring = false;   // on for shooting (not merely idling)
    private PoseSanity poseSanity;
    // Driver's aim correction, radians CCW, added to the auto-aim heading. Kept until X resets it.
    private double aimNudgeRad = 0.0;

    // Edge-detect state (a press fires once, not every loop).
    private boolean dpadDownLast, dpadLeftLast, dpadRightLast, dpadUpLast, bLast, xLast, lbLast, rbLast, yLast;
    private boolean gp2BarLast;

    // Loop time for the driver display: the period from the start of one loop to the start of the
    // next, ms. Display only; nothing reads it to decide anything.
    private final LoopTimes loopTimes = new LoopTimes(LOOP_TIME_WINDOW);
    // The last loop's time in its three hardware-heavy sections, ms (display only).
    private final ElapsedTime sectionTimer = new ElapsedTime();
    private double odoMs, mechMs, driveMs;

    @Override
    public void runOpMode() {
        robot = new BioHorsRobot(hardwareMap, telemetry);
        robot.useManualBulkReads();   // one bulk read per hub per loop; beginLoop() at each loop's top
        localizer = Constants.createLocalizer(hardwareMap);
        pollenSpeedTable = new DistanceSpeedTable(
                MechanismConstants.POLLEN_SPEED_TABLE_DISTANCE_IN, MechanismConstants.POLLEN_SPEED_TABLE_RPM);
        nectarSpeedTable = new DistanceSpeedTable(
                MechanismConstants.NECTAR_SPEED_TABLE_DISTANCE_IN, MechanismConstants.NECTAR_SPEED_TABLE_RPM);
        AimVelocityFilter velocityFilter = new AimVelocityFilter(AIM_VELOCITY_ALPHA,
                Math.max(Constants.MAX_FORWARD_IN_PER_S, Constants.MAX_STRAFE_IN_PER_S));
        poseSanity = new PoseSanity(Math.max(Constants.MAX_FORWARD_IN_PER_S, Constants.MAX_STRAFE_IN_PER_S));
        pollenTrimRpm = savedTrim(KEY_POLLEN_TRIM);
        nectarTrimRpm = savedTrim(KEY_NECTAR_TRIM);

        Alliance saved = PoseHandoff.savedAlliance();
        double poseAgeS = PoseHandoff.savedPoseAgeS();
        double[] savedPose = PoseHandoff.savedPose();
        PoseHandoff.clearPose(); // taken once: a later teleop without an auto must not reuse it
        boolean poseTooOld = savedPose == null && !Double.isNaN(poseAgeS);
        if (saved != null) alliance = saved;
        poseFromAuto = savedPose != null;
        if (poseFromAuto) {
            localizer.setPose(new Pose(savedPose[0], savedPose[1], savedPose[2]));
        } else {
            localizer.setPose(defaultStartPose(alliance));
        }
        targetCell = FieldTargets.upCellAtKickoff(alliance);

        // ----- INIT: pick the alliance -----
        while (!isStarted() && !isStopRequested()) {
            robot.beginLoop();
            Alliance picked = null;
            if (gamepad1.dpad_left) picked = Alliance.RED;
            if (gamepad1.dpad_right) picked = Alliance.BLUE;
            if (picked != null && picked != alliance) {
                alliance = picked;
                targetCell = FieldTargets.upCellAtKickoff(alliance);
                if (!poseFromAuto) localizer.setPose(defaultStartPose(alliance));
            }
            // Track the mechanism buttons during INIT too, so a button still held at PLAY (the
            // dpad from picking the alliance, say) is not read as a fresh press on the first loop.
            seedEdgeDetectors();
            if (gamepad1.back && (pollenTrimRpm != 0.0 || nectarTrimRpm != 0.0)) {
                pollenTrimRpm = 0.0;
                nectarTrimRpm = 0.0;
                saveTrims();
            }
            localizer.update();
            targetCell = FieldTargets.cellForHalf(localizer.pose().y(), targetCell);
            telemetry.addData("Alliance", "%s  (dpad left = RED, dpad right = BLUE)", alliance);
            telemetry.addData("Start pose", poseFromAuto ? "from auto"
                    : poseTooOld ? String.format(java.util.Locale.ROOT,
                            "default: the auto's pose is %.0f s old, not used", poseAgeS)
                    : "default (unmeasured)");
            addPoseTelemetry();
            telemetry.addData("Trims", "pollen %+.0f, nectar %+.0f rpm (from the last teleop; back = clear)",
                    pollenTrimRpm, nectarTrimRpm);
            List<String> checks = PreMatchCheck.lines(robot);
            telemetry.addData("Check", PreMatchCheck.allOk(checks) ? "ALL OK" : "FIX BEFORE PLAY");
            for (String c : checks) telemetry.addLine("  " + c);
            telemetry.addLine("  " + (poseFromAuto ? "OK auto pose waiting (used)" : "-- no auto pose: default start"));
            telemetry.addData("Status", "Initialized -- shooters OFF, gates CLOSED");
            telemetry.update();
        }
        if (isStopRequested()) {
            robot.stop();
            return;
        }

        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime sincePlay = new ElapsedTime();
        ElapsedTime sprintTimer = new ElapsedTime();     // how long the stick has been pushed past the auto-stow line
        ElapsedTime sinceAutoStow = new ElapsedTime();
        boolean autoStowed = false;
        ElapsedTime xHold = new ElapsedTime();
        boolean xArmed = false;       // X went down during PLAY and has not reset the pose yet
        boolean pollenFaultLast = false, nectarFaultLast = false;
        EndgameAlerts alerts = new EndgameAlerts();
        LowBatteryWarning battery = new LowBatteryWarning();
        Pose lastPose = localizer.pose();
        ElapsedTime sinceRumble = new ElapsedTime();
        sinceRumble.reset();
        boolean rumbledOnce = false;
        // Its own timer, apart from loopTimer (whose dt feeds the velocity), so the readout cannot
        // disturb that math. ElapsedTime runs on sim time under SimLoop, never the wall clock.
        ElapsedTime loopTimeTimer = new ElapsedTime();
        boolean firstLoop = true;

        while (opModeIsActive()) {
            // The first loop has no previous start to measure from; skipping it also keeps the
            // INIT-to-PLAY gap out of the peak.
            if (!firstLoop) loopTimes.record(loopTimeTimer.milliseconds());
            loopTimeTimer.reset();
            firstLoop = false;

            robot.beginLoop();
            sectionTimer.reset();
            localizer.update();
            odoMs = sectionTimer.milliseconds();
            Pose pose = localizer.pose();
            double dt = loopTimer.seconds();
            loopTimer.reset();
            // Pinpoint READY and real numbers, and a pose the robot could really have.
            // Judged on the time since the last pose it checked, not this loop's dt: travel while
            // the pose was unusable is not a jump.
            if (poseUsable(pose)) poseSanity.check(pose.x(), pose.y(), sincePlay.seconds());
            boolean poseOk = poseUsable(pose) && poseSanity.fault().isEmpty();

            // ----- Field velocity for the aim feedforward and lead: the Pinpoint's own, else the
            // pose change over the loop; smoothed and clamped. None usable: zero this loop. -----
            double rawVx = Double.NaN;
            double rawVy = Double.NaN;
            if (poseOk) {
                Velocity pv = pinpointVelocity();
                if (pv != null && Double.isFinite(pv.vx) && Double.isFinite(pv.vy)) {
                    rawVx = pv.vx;
                    rawVy = pv.vy;
                } else if (lastPose != null && dt > MIN_VELOCITY_DT_S && dt < MAX_VELOCITY_DT_S
                        && Double.isFinite(lastPose.x()) && Double.isFinite(lastPose.y())) {
                    rawVx = (pose.x() - lastPose.x()) / dt;
                    rawVy = (pose.y() - lastPose.y()) / dt;
                }
            }
            double[] v = velocityFilter.update(rawVx, rawVy);
            double vx = v[0];
            double vy = v[1];
            lastPose = pose;

            // ----- Target: the cell of our hive on the robot's half of the field -----
            if (poseOk) targetCell = FieldTargets.cellForHalf(pose.y(), targetCell);
            double[] cell = FieldTargets.cellAimPoint(alliance, targetCell);
            // The flywheel speed uses the TRUE distance; the aim uses the lead-shifted point.
            double distanceIn = poseOk ? Math.hypot(cell[0] - pose.x(), cell[1] - pose.y()) : Double.NaN;
            double[] aimPoint = poseOk
                    ? AimController.leadAimPoint(pose.x(), pose.y(), vx, vy, cell[0], cell[1],
                            AimController.BALL_GROUND_SPEED_IN_PER_S)
                    : cell;
            // ----- Aim nudge: while aiming, each bumper press moves the aim one step (left bumper
            // left, right bumper right). Out of aim the bumpers keep their own jobs. -----
            boolean aimHeld = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            boolean lbNow = gamepad1.left_bumper || gamepad2.left_bumper;
            boolean rbNow = gamepad1.right_bumper || gamepad2.right_bumper;
            if (aimHeld) {
                if (lbNow && !lbLast) aimNudgeRad = Math.min(AIM_NUDGE_MAX_RAD, aimNudgeRad + AIM_NUDGE_STEP_RAD);
                if (rbNow && !rbLast) aimNudgeRad = Math.max(-AIM_NUDGE_MAX_RAD, aimNudgeRad - AIM_NUDGE_STEP_RAD);
            }
            rbLast = rbNow;
            double headingErrorRad = poseOk
                    ? AimController.wrap(AimController.desiredHeading(pose.x(), pose.y(), aimPoint[0], aimPoint[1])
                            + aimNudgeRad - pose.heading())
                    : Double.NaN;

            // ----- Drive, with aim overriding manual turn while left trigger is held -----
            // Slow mode is the right bumper, but not while aiming: there it nudges the aim.
            boolean slowHeld = gamepad1.right_bumper && !aimHeld;
            double scale = slowHeld ? SLOW_DRIVE_SCALE : NORMAL_DRIVE_SCALE;
            // Bar DOWN: optionally stow it on a sustained sprint, else cap the speed. The bar is
            // read as it stands from last loop's toggle (one loop late, 20 ms).
            boolean sprinting = !slowHeld
                    && Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) >= BAR_AUTO_STOW_STICK;
            if (!sprinting || robot.flowerBar.position() != FlowerBarController.Position.DOWN) sprintTimer.reset();
            if (BAR_AUTO_STOW_ENABLED && sprintTimer.seconds() >= BAR_AUTO_STOW_S) {
                robot.flowerBar.setDown(false);
                autoStowed = true;
                sinceAutoStow.reset();
                sprintTimer.reset();
            }
            boolean barCapped = robot.flowerBar.position() == FlowerBarController.Position.DOWN
                    && BAR_DOWN_SPEED_CAP < 1.0;
            if (barCapped) scale = Math.min(scale, BAR_DOWN_SPEED_CAP);
            double axial = DriveController.shapeTranslation(-gamepad1.left_stick_y);
            double lateral = DriveController.shapeTranslation(gamepad1.left_stick_x);
            boolean aiming = aimHeld && poseOk;
            if (aiming) {
                // The nudge is passed as a heading offset: the aim turns until heading - nudge
                // faces the cell, i.e. the cell's bearing plus the nudge.
                double yaw = aim.yawCommand(pose.x(), pose.y(), pose.heading() - aimNudgeRad, vx, vy,
                        aimPoint[0], aimPoint[1]);
                // Yaw has priority: translation gets only the headroom the aim yaw leaves, so the
                // mecanum normalization never shrinks the yaw while the driver strafes hard. The
                // aim yaw is not slowed by slow mode: it is already capped.
                double a = axial * scale;
                double l = lateral * scale;
                double room = 1.0 - Math.abs(yaw);
                double used = Math.abs(a) + Math.abs(l);
                if (used > room && used > 1e-9) {
                    a *= room / used;
                    l *= room / used;
                }
                sectionTimer.reset();
                robot.drive.setDriveShaped(a, l, yaw, 1.0);
                driveMs = sectionTimer.milliseconds();
            } else {
                sectionTimer.reset();
                robot.drive.setDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x,
                        gamepad1.right_stick_x, scale);
                driveMs = sectionTimer.milliseconds();
            }

            // ----- Shooters: on while dpad down has them toggled on, or while aiming (held through
            // an open volley). Dpad left/right trims both by the same step. Each target is its distance table's rpm
            // plus its trim. -----
            boolean dpadDownNow = gamepad1.dpad_down || gamepad2.dpad_down;
            if (dpadDownNow && !dpadDownLast) shootersToggledOn = !shootersToggledOn;
            dpadDownLast = dpadDownNow;
            aimSpinUp = aiming || (aimSpinUp && gatesRequested);
            // Y starts the volley, or cancels a running one. Its spin-up is on top of the others,
            // so when it ends the shooters fall back to what dpad down and aim have them doing.
            boolean yNow = gamepad1.y || gamepad2.y;
            if (yNow && !yLast) volley.press();
            yLast = yNow;
            boolean shootersOn = shootersToggledOn || aimSpinUp || volley.wantsShooters();
            // Idle: the motors turn slowly, but to the fire interlock and the display they are OFF.
            boolean idling = !shootersOn && MechanismConstants.SHOOTER_IDLE_ENABLED;
            shootersFiring = shootersOn;
            robot.pollenShooter.setShooterOn(shootersOn || idling);
            robot.nectarShooter.setShooterOn(shootersOn || idling);

            double pollenTableRpm = pollenSpeedTable.rpmAt(distanceIn, MechanismConstants.POLLEN_SHOOTER.targetRpm);
            double nectarTableRpm = nectarSpeedTable.rpmAt(distanceIn, MechanismConstants.NECTAR_SHOOTER.targetRpm);
            double pollenTrimBefore = pollenTrimRpm;
            double nectarTrimBefore = nectarTrimRpm;

            // The rpm trim is gamepad1's alone (the team, 2026-11-06): gamepad2 cannot change it.
            boolean dpadLeftNow = gamepad1.dpad_left;
            if (dpadLeftNow && !dpadLeftLast) {
                pollenTrimRpm = trimmed(pollenTrimRpm, -MechanismConstants.SHOOTER_TRIM_STEP_RPM, pollenTableRpm);
                nectarTrimRpm = trimmed(nectarTrimRpm, -MechanismConstants.SHOOTER_TRIM_STEP_RPM, nectarTableRpm);
            }
            dpadLeftLast = dpadLeftNow;

            boolean dpadRightNow = gamepad1.dpad_right;
            if (dpadRightNow && !dpadRightLast) {
                pollenTrimRpm = trimmed(pollenTrimRpm, MechanismConstants.SHOOTER_TRIM_STEP_RPM, pollenTableRpm);
                nectarTrimRpm = trimmed(nectarTrimRpm, MechanismConstants.SHOOTER_TRIM_STEP_RPM, nectarTableRpm);
            }
            dpadRightLast = dpadRightNow;

            lbLast = lbNow;


            if (pollenTrimRpm != pollenTrimBefore || nectarTrimRpm != nectarTrimBefore) saveTrims();
            if (idling) {
                robot.pollenShooter.setTargetRpm(MechanismConstants.SHOOTER_IDLE_RPM);
                robot.nectarShooter.setTargetRpm(MechanismConstants.SHOOTER_IDLE_RPM);
            } else {
                applyTarget(robot.pollenShooter, pollenTableRpm, pollenTrimRpm, pollenTrimRpm != pollenTrimBefore);
                applyTarget(robot.nectarShooter, nectarTableRpm, nectarTrimRpm, nectarTrimRpm != nectarTrimBefore);
            }

            sectionTimer.reset();
            robot.updateMechanisms();
            mechMs = sectionTimer.milliseconds();

            // Rumble once (with cooldown) when either shooter first reaches its target.
            // Read both flags every loop so neither stays latched.
            boolean pollenReached = robot.pollenShooter.justReachedTarget();
            boolean nectarReached = robot.nectarShooter.justReachedTarget();
            if (shootersOn && (pollenReached || nectarReached)
                    && (!rumbledOnce || sinceRumble.seconds() >= RUMBLE_COOLDOWN_S)) {
                try {
                    gamepad1.rumble(220);
                    gamepad2.rumble(220);
                } catch (Throwable ignored) {
                }
                sinceRumble.reset();
                rumbledOnce = true;
            }

            // ----- Gates: B toggles both open / closed, with no pose or aim check -----
            boolean bNow = gamepad1.b || gamepad2.b;
            if (bNow && !bLast && !volley.running()) {   // B is ignored while the volley runs
                gatesRequested = !gatesRequested;
            }
            bLast = bNow;
            // Limp mode: a shooter with a latched encoder fault is left out of the interlock and its
            // gate stays shut, so the healthy one fires alone.
            boolean pollenFault = robot.pollenShooter.encoderFault();
            boolean nectarFault = robot.nectarShooter.encoderFault();
            if ((pollenFault && !pollenFaultLast) || (nectarFault && !nectarFaultLast)) {
                try {
                    gamepad1.rumble(1.0, 0.0, 1000);   // left side only: unlike every other cue
                    gamepad2.rumble(1.0, 0.0, 1000);
                } catch (Throwable ignored) {
                }
            }
            pollenFaultLast = pollenFault;
            nectarFaultLast = nectarFault;
            // The volley fires once every healthy shooter is at speed (or its spin-up time is up).
            volley.update((!pollenFault || !nectarFault)
                    && (pollenFault || robot.pollenShooter.isAtTarget())
                    && (nectarFault || robot.nectarShooter.isAtTarget()));
            boolean requested = gatesRequested || volley.requestsGates();
            FireGate.Decision fire = FireGate.decide(poseOk, headingErrorRad, AimController.ON_TARGET_TOLERANCE_RAD,
                    fireState(robot.pollenShooter, shootersOn && !pollenFault),
                    fireState(robot.nectarShooter, shootersOn && !nectarFault));
            // FireGate no longer holds the gates: it only tells the driver whether a shot would score.
            boolean gatesOpen = requested;
            robot.pollenGate.setClosed(!gatesOpen || pollenFault);
            robot.nectarGate.setClosed(!gatesOpen || nectarFault);

            // ----- Flower bar: gamepad1's dpad up toggles down / stowed. Gamepad2's only control is its
            // left trigger: pulled puts the bar down, let go stows it (the team, 2026-11-06). Both act on
            // the change, so either driver's last move wins. -----
            boolean dpadUpNow = gamepad1.dpad_up;
            if (dpadUpNow && !dpadUpLast) robot.flowerBar.toggle();
            dpadUpLast = dpadUpNow;
            boolean gp2BarNow = gamepad2.left_trigger > TRIGGER_THRESHOLD;
            if (gp2BarNow != gp2BarLast) robot.flowerBar.setDown(gp2BarNow);
            gp2BarLast = gp2BarNow;

            // ----- X held RESET_HOLD_S: reset the pose to the reset spot (wipes Pinpoint drift). The
            // driver puts the robot there first: pushed into the corner past the loading zone, back
            // on the west wall, side on the north wall, intake facing the field. Once per hold; a tap does nothing. -----
            boolean xNow = gamepad1.x || gamepad2.x;
            if (xNow && !xLast) {
                xHold.reset();
                xArmed = true;
            }
            if (!xNow) xArmed = false;
            if (xArmed && xHold.seconds() >= RESET_HOLD_S) {
                xArmed = false;
                localizer.setPose(resetPose(alliance));
                lastPose = null;            // no velocity across the jump
                velocityFilter.reset();
                poseSanity.reset();         // the driver has put the pose right: trust it again
                aimNudgeRad = 0.0;          // a fresh pose starts with no aim correction
                gamepad1.rumble(120);
            }
            xLast = xNow;

            // ----- Intake: right trigger in; a stalled intake reverses briefly. During the volley the
            // trigger is locked out and the intake feeds only while the gates are really open. -----
            boolean triggerHeld = gamepad1.right_trigger > TRIGGER_THRESHOLD || gamepad2.right_trigger > TRIGGER_THRESHOLD;
            if (volley.running() && !(volley.requestsGates() && gatesOpen) && triggerHeld) {
                // The volley stops the intake, not the driver: a jam give-up must outlast it.
                robot.intake.setPower(robot.intakeJam.hold());
            } else {
                double intakeRequest = 0.0;
                if (volley.running()) {
                    if (volley.requestsGates() && gatesOpen) intakeRequest = IntakeController.INTAKE_POWER;
                } else if (gamepad1.a || gamepad2.a) {
                    intakeRequest = IntakeController.OUTTAKE_POWER;   // A held: outtake, over the trigger
                } else if (triggerHeld) {
                    intakeRequest = IntakeController.INTAKE_POWER;
                }
                robot.intake.setPower(robot.intakeJam.power(intakeRequest));
            }

            // ----- Telemetry: the driving display, five lines and nothing else -----
            // ----- Match cues and the battery -----
            EndgameAlerts.Cue cue = alerts.update(sincePlay.seconds());
            if (cue == EndgameAlerts.Cue.ENDGAME) {
                gamepad1.rumbleBlips(3);
                gamepad2.rumbleBlips(3);
            } else if (cue == EndgameAlerts.Cue.FINAL_WARNING) {
                gamepad1.rumble(800);
                gamepad2.rumble(800);
            }
            battery.update(robot.batteryVolts(), dt);
            double leftS = EndgameAlerts.remainingS(sincePlay.seconds());

            String fireText = fire.clear ? "READY" : "NOT READY: " + fire.blockedReason;
            // From the gates as commanded: a faulted shooter's gate stays shut even when asked open.
            if (!robot.pollenGate.isClosed() || !robot.nectarGate.isClosed()) fireText += " | GATES OPEN";
            if (volley.running()) fireText += " | Y SEQ";
            if (robot.intakeJam.reversing()) fireText += " | INTAKE JAM: reversing";
            if (robot.intakeJam.givenUp()) fireText += " | INTAKE JAMMED: clear by hand";
            if (pollenFault && nectarFault) fireText += " | BOTH SHOOTERS FAULT: no shooting";
            else if (pollenFault) fireText += " | POLLEN FAULT: nectar only";
            else if (nectarFault) fireText += " | NECTAR FAULT: pollen only";
            if (leftS <= EndgameAlerts.ENDGAME_S) {
                fireText += String.format(java.util.Locale.ROOT, " | ENDGAME %.0f s", Math.max(0.0, Math.ceil(leftS)));
            }
            if (barCapped) fireText += " | BAR DOWN: slow";
            if (autoStowed && sinceAutoStow.seconds() < AUTO_STOWED_SHOWN_S) fireText += " | BAR STOWED (sprint)";
            if (loopTimes.hasSample() && loopTimes.averageMs() > SLOW_LOOP_MS) {
                fireText += String.format(java.util.Locale.ROOT, " | SLOW LOOP %.0f ms", loopTimes.averageMs());
            }
            if (battery.low()) fireText += String.format(java.util.Locale.ROOT, " | LOW BATTERY %.1f V", battery.volts());
            telemetry.addData("Fire", fireText);
            addPoseTelemetry();
            addShooterTelemetry("Pollen", robot.pollenShooter);
            addShooterTelemetry("Nectar", robot.nectarShooter);
            addLoopTimeTelemetry();
            telemetry.update();
        }

        robot.stop();
    }

    /** Sets every edge detector to the buttons' current state. */
    private void seedEdgeDetectors() {
        dpadDownLast = gamepad1.dpad_down || gamepad2.dpad_down;
        dpadLeftLast = gamepad1.dpad_left;
        dpadRightLast = gamepad1.dpad_right;
        xLast = gamepad1.x || gamepad2.x;
        dpadUpLast = gamepad1.dpad_up;
        gp2BarLast = gamepad2.left_trigger > TRIGGER_THRESHOLD;
        bLast = gamepad1.b || gamepad2.b;
        lbLast = gamepad1.left_bumper || gamepad2.left_bumper;
        rbLast = gamepad1.right_bumper || gamepad2.right_bumper;
        yLast = gamepad1.y || gamepad2.y;
    }

    /** The pose X resets to for an alliance: the RED value, point-mirrored for BLUE. */
    static Pose resetPose(Alliance alliance) {
        if (alliance == Alliance.RED) return new Pose(RESET_X_IN, RESET_Y_IN, RESET_HEADING_RAD);
        return new Pose(-RESET_X_IN, -RESET_Y_IN, AimController.wrap(RESET_HEADING_RAD + Math.PI));
    }

    /** The default start pose for an alliance: the RED value, point-mirrored for BLUE. */
    static Pose defaultStartPose(Alliance alliance) {
        if (alliance == Alliance.RED) {
            return new Pose(DEFAULT_START_X_IN, DEFAULT_START_Y_IN, DEFAULT_START_HEADING_RAD);
        }
        return new Pose(-DEFAULT_START_X_IN, -DEFAULT_START_Y_IN,
                AimController.wrap(DEFAULT_START_HEADING_RAD + Math.PI));
    }

    /** A pose may be used for aiming only when the Pinpoint is READY and the numbers are real. */
    private boolean poseUsable(Pose pose) {
        return robot.pinpointReady() && pose != null
                && Double.isFinite(pose.x()) && Double.isFinite(pose.y()) && Double.isFinite(pose.heading());
    }

    /** The Pinpoint's own field velocity (in/s) through the localizer, or null if it has none. */
    private Velocity pinpointVelocity() {
        try {
            return localizer.velocity();
        } catch (Exception e) {
            return null;
        }
    }

    /**
     * A trim after one press, never taking the shooter's target below zero. The step starts from
     * the trim as it currently applies (a trim below -table only clamps the target at zero), so a
     * press always moves the target by one step even after the table rpm has dropped.
     */
    static double trimmed(double trimRpm, double stepRpm, double tableRpm) {
        double effective = Math.max(-tableRpm, trimRpm);
        return Math.max(-tableRpm, effective + stepRpm);
    }

    /**
     * Sets a shooter's target to its table rpm plus trim. A table drift smaller than
     * MechanismConstants.SPEED_TABLE_UPDATE_STEP_RPM is ignored, so pose jitter does not reset the
     * shooter's integral every loop; a trim press always applies.
     */
    private static void applyTarget(ShooterController shooter, double tableRpm, double trimRpm, boolean trimChanged) {
        double want = Math.max(0.0, tableRpm + trimRpm);
        if (!Double.isFinite(want)) return;
        if (trimChanged || Math.abs(want - shooter.getTargetRpm()) >= MechanismConstants.SPEED_TABLE_UPDATE_STEP_RPM) {
            shooter.setTargetRpm(want);
        }
    }

    /** What the interlock sees: a shooter merely idling counts as OFF, never as ready. */
    private static FireGate.Shooter fireState(ShooterController s, boolean firing) {
        return new FireGate.Shooter(s.getLabel(), firing && s.isShooterOn(), s.isAtTarget(), s.getTargetRpm(), s.getCurrentRpm());
    }

    /** A trim carried over from the last teleop, or 0. */
    private static double savedTrim(String key) {
        Object t = blackboard.get(key);
        return t instanceof Double && Double.isFinite((Double) t) ? (Double) t : 0.0;
    }

    private void saveTrims() {
        blackboard.put(KEY_POLLEN_TRIM, pollenTrimRpm);
        blackboard.put(KEY_NECTAR_TRIM, nectarTrimRpm);
    }

    private void addPoseTelemetry() {
        Pose p = localizer.pose();
        String why = !poseUsable(p) ? "(INVALID)"
                : poseSanity != null && !poseSanity.fault().isEmpty()
                        ? "(INVALID: " + poseSanity.fault() + ", press X at the reset spot)" : "";
        String nudge = aimNudgeRad == 0.0 ? ""
                : String.format(java.util.Locale.ROOT, " nudge %+.0f deg", Math.toDegrees(aimNudgeRad));
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.1f deg%s %s",
                p.x(), p.y(), Math.toDegrees(p.heading()), nudge, why);
    }

    /**
     * {@code current / target rpm STATE}: OFF, SPINNING UP (on, not at target) or OK; ENCODER? once
     * the encoder check has found the wheel driven but silent (it then runs on feedforward alone).
     * OFF, coasting: switched off (no power) but the flywheel still turning down, since the shooter
     * motors FLOAT; the target shown is what it would spin to if switched on again.
     */
    private void addShooterTelemetry(String label, ShooterController s) {
        String state = s.encoderReversed() ? "ENCODER REVERSED? (reads backwards)"
                : s.encoderFault() ? "ENCODER? (no speed reading)"
                : !s.isShooterOn() ? (s.getCurrentRpm() > MechanismConstants.SHOOTER_COAST_SHOW_RPM ? "OFF, coasting" : "OFF")
                : !shootersFiring ? "IDLE"
                : s.isAtTarget() ? "OK" : "SPINNING UP";
        telemetry.addData(label, "%.0f / %.0f rpm %s", s.getCurrentRpm(), s.getTargetRpm(), state);
    }

    /** {@code last ms (avg over the last LOOP_TIME_WINDOW loops, max since PLAY)}. */
    private void addLoopTimeTelemetry() {
        if (!loopTimes.hasSample()) {
            telemetry.addData("Loop", "-- ms (avg --, max --)");
            return;
        }
        // Where the last loop went: odometry (the Pinpoint's I2C read), mechanisms (the hubs' bulk
        // read, both shooter loops and their writes) and the four drive writes.
        telemetry.addData("Loop", "%.1f ms (avg %.1f, max %.1f) | odo %.1f mech %.1f drive %.1f",
                loopTimes.lastMs(), loopTimes.averageMs(), loopTimes.peakMs(), odoMs, mechMs, driveMs);
    }

    /** Loop periods, ms: the last one, the mean of the last {@code window}, and the peak of all. */
    static final class LoopTimes {
        private final double[] windowMs;
        private int count;
        private int next;
        private double lastMs = Double.NaN;
        private double peakMs = Double.NaN;

        LoopTimes(int window) {
            windowMs = new double[window];
        }

        void record(double ms) {
            lastMs = ms;
            peakMs = Double.isNaN(peakMs) ? ms : Math.max(peakMs, ms);
            windowMs[next] = ms;
            next = (next + 1) % windowMs.length;
            if (count < windowMs.length) count++;
        }

        boolean hasSample() {
            return count > 0;
        }

        double lastMs() {
            return lastMs;
        }

        /** Mean of the last {@code window} periods (fewer until that many are recorded); NaN if none. */
        double averageMs() {
            if (count == 0) return Double.NaN;
            double sum = 0.0;
            for (int i = 0; i < count; i++) sum += windowMs[i];
            return sum / count;
        }

        double peakMs() {
            return peakMs;
        }
    }
}
