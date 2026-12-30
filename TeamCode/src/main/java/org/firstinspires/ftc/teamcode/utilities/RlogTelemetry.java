package org.firstinspires.ftc.teamcode.utilities;

import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.rlog.RLOGServer;
import org.psilynx.psikit.core.rlog.RLOGWriter;
import org.psilynx.psikit.core.wpi.math.Pose2d;
import org.psilynx.psikit.core.wpi.math.Pose3d;
import org.psilynx.psikit.core.wpi.math.Rotation2d;
import org.psilynx.psikit.core.wpi.math.Rotation3d;
import org.psilynx.psikit.core.wpi.math.Translation3d;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * Robot telemetry as a PsiKit RLOG, for SolversScope and AdvantageScope.
 *
 * While an OpMode runs, every loop is recorded under keys with their units in the name
 * ("Shooter/measuredRpm", "Turret/commandDeg"), and
 *   - written to a file on the Control Hub: /sdcard/FIRST/PsiKit/&lt;OpMode&gt;-&lt;date&gt;.rlog
 *     (pull it with the REV Hardware Client or adb, and open it in SolversScope), and
 *   - served live on port 5800 (SolversScope: File, Connect to Robot, RLOG Server, robot address
 *     192.168.43.1).
 *
 * Competition rule R704: no live telemetry over Wi-Fi at an event. Set LIVE_SERVER false there;
 * the file is still written.
 *
 * Log output is guarded; a failure disables logging and schedules cleanup off the control thread.
 * Off the robot (the sim tests on a PC) there is no /sdcard/FIRST, so it stays off unless a test
 * points DIR somewhere real.
 */
public final class RlogTelemetry {

    /** SET BY HAND: turn the whole log off. */
    public static boolean ENABLED = true;
    /** SET BY HAND (2026-12-12): live Wi-Fi streaming is opt-in; keep the control link quiet. */
    public static boolean LIVE_SERVER = false;
    /** Where the files go. Logging runs only when this folder's parent exists (the Control Hub's
     *  /sdcard/FIRST, which always does). */
    public static String DIR = "/sdcard/FIRST/PsiKit";
    /** A fixed file name (tests); null = the OpMode's name and the date. */
    public static String FILE_NAME = null;

    private static boolean running = false;
    private static String lastError = null;
    private static boolean ownsLogger;
    private static volatile Thread cleanupThread;
    /** SET BY HAND: bound STOP/start cleanup wait; ACTIVE failure cleanup never waits. */
    private static final long CLEANUP_WAIT_MS = 100;

    private RlogTelemetry() {
    }

    /**
     * Starts the log for one OpMode run. {@code clockSeconds} is the log's time base (the OpMode's
     * own timer, so it reads sim time in the sim). Returns true if it is logging.
     */
    public static boolean start(String opModeName, DoubleSupplier clockSeconds) {
        stop();
        if (!ENABLED) return false;
        if (isCleanupPending()) {
            lastError = "Previous log cleanup still pending; logging skipped";
            return false;
        }
        try {
            File dir = new File(DIR);
            File parent = dir.getAbsoluteFile().getParentFile();
            if (parent == null || !parent.isDirectory()) return false;   // not on a robot
            if (!dir.isDirectory() && !dir.mkdirs()) return false;
            String file = FILE_NAME != null ? FILE_NAME
                    : opModeName + "-" + new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.ROOT).format(new Date()) + ".rlog";
            ownsLogger = true;
            Logger.reset();
            // PsiKit's console capture retains all output and recopies it each loop. Android
            // logcat already retains console diagnostics without allocating that growing buffer.
            Logger.disableConsoleCapture();
            Logger.setTimeSource(clockSeconds);
            Logger.recordMetadata("OpMode", opModeName);
            Logger.recordMetadata("Robot", "BioHORS V2");
            Logger.addDataReceiver(new RLOGWriter(dir.getPath() + File.separator, file));
            if (LIVE_SERVER) Logger.addDataReceiver(new RLOGServer());
            Logger.start();
            running = true;
            lastError = null;
        } catch (Throwable t) {
            fail(t);
        }
        return running;
    }

    /** Call at the top of each loop. */
    public static void beginLoop() {
        if (!running) return;
        try {
            Logger.periodicBeforeUser();
        } catch (Throwable t) {
            fail(t);
        }
    }

    /** Call at the end of each loop, after every record: sends the loop's values out. */
    public static void endLoop() {
        if (!running) return;
        try {
            Logger.periodicAfterUser(0.0, 0.0);
            if (Logger.getReceiverQueueFault()) {
                fail(new IllegalStateException("Log receiver queue full; logging disabled"));
            }
        } catch (Throwable t) {
            fail(t);
        }
    }

    /** Ends the log (closes the file and the server). Safe to call more than once. */
    public static void stop() {
        requestCleanup();
        Thread cleanup = cleanupThread;
        if (cleanup != null) {
            try { cleanup.join(CLEANUP_WAIT_MS); }
            catch (InterruptedException e) { Thread.currentThread().interrupt(); }
        }
    }

    public static boolean isCleanupPending() {
        Thread cleanup = cleanupThread;
        return cleanup != null && cleanup.isAlive();
    }

    private static void requestCleanup() {
        running = false;
        if (!ownsLogger) return;
        ownsLogger = false;
        // Logger.reset() joins its receiver without a deadline. A stalled file/socket must
        // disable logging rather than block drive/STOP or the next OpMode's control thread.
        Thread cleanup = new Thread(RlogTelemetry::shutDownLogger, "BioHORS-log-cleanup");
        cleanup.setDaemon(true);
        cleanupThread = cleanup;
        cleanup.start();
    }

    /** Ends and clears PsiKit's Logger (its file, its server, its receivers), whatever state it is in. */
    private static void shutDownLogger() {
        try {
            Logger.end();
        } catch (Throwable ignored) {
        }
        try {
            Logger.reset();
        } catch (Throwable ignored) {
        }
    }

    public static boolean isRunning() {
        return running;
    }

    /** Why logging stopped, or null. Shown on the Driver Hub. */
    public static String lastError() {
        return lastError;
    }

    public static void record(String key, double value) {
        if (!running) return;
        try {
            Logger.recordOutput(key, value);
        } catch (Throwable t) {
            fail(t);
        }
    }

    public static void record(String key, boolean value) {
        if (!running) return;
        try {
            Logger.recordOutput(key, value);
        } catch (Throwable t) {
            fail(t);
        }
    }

    public static void record(String key, String value) {
        if (!running) return;
        try {
            Logger.recordOutput(key, value);
        } catch (Throwable t) {
            fail(t);
        }
    }

    /** The robot on the field views ("Field/Robot"), from our field frame. */
    public static void recordPose(double xIn, double yIn, double headingRad) {
        if (!running) return;
        try {
            Logger.recordOutput("Field/Robot", Pose2d.struct, fieldPose(xIn, yIn, headingRad));
            Logger.recordOutput("Drive/xIn", xIn);
            Logger.recordOutput("Drive/yIn", yIn);
            Logger.recordOutput("Drive/headingDeg", Math.toDegrees(headingRad));
        } catch (Throwable t) {
            fail(t);
        }
    }

    /** Every V2 mechanism, as the robot code sees it this loop. */
    public static void recordV2(BioHorsV2Robot robot, double flywheelSpinRad) {
        if (!running) return;
        try {
            Logger.recordOutput("Shooter/targetRpm", robot.shooter.getTargetRpm());
            Logger.recordOutput("Shooter/measuredRpm", robot.shooter.getCurrentRpm());
            Logger.recordOutput("Shooter/errorRpm", robot.shooter.getTargetRpm() - robot.shooter.getCurrentRpm());
            Logger.recordOutput("Shooter/power", robot.shooter.getLastAppliedPower());
            Logger.recordOutput("Shooter/on", robot.shooter.isShooterOn());
            Logger.recordOutput("Shooter/atTarget", robot.shooter.isAtTarget());
            Logger.recordOutput("Shooter/encoderFault", robot.shooter.encoderFault());
            Logger.recordOutput("Turret/commandDeg", robot.turret.commandDeg());
            Logger.recordOutput("Turret/setpointDeg", robot.turret.setpointDeg());
            Logger.recordOutput("Turret/estimatedDeg", robot.turret.estimatedAngleDeg());
            if (!Double.isNaN(robot.turret.measuredDeg())) Logger.recordOutput("Turret/measuredDeg", robot.turret.measuredDeg());
            Logger.recordOutput("Turret/jammed", robot.turret.jammed());
            Logger.recordOutput("Turret/onTarget", robot.turret.isOnTarget());
            Logger.recordOutput("Turret/reachable", robot.turret.lastCommandReachable());
            Logger.recordOutput("Intake/power", robot.intake.getPower());
            if (V2Constants.SHOOTER_TWO_MOTORS) Logger.recordOutput("Shooter/secondMotorFault", robot.shooter.secondMotorFault());
            Logger.recordOutput("Intake/amps", robot.intakeFull.amps());
            Logger.recordOutput("Intake/full", robot.intakeFull.isFull());
            Logger.recordOutput("Transfer/power", robot.transfer.getPower());
            Logger.recordOutput("Transfer/speedFraction", robot.pollenAboard.speedFraction());
            Logger.recordOutput("Transfer/stackAtLeast", robot.stack.atLeast());
            Logger.recordOutput("Transfer/pollenAboard", robot.pollenAboard.anyAboard());
            Logger.recordOutput("Gate/closed", robot.gate.isClosed());
            Logger.recordOutput("Lights/position", robot.lights.shownPosition());
            boolean barDown = robot.flowerBar != null && robot.flowerBar.isDown();
            Logger.recordOutput("FlowerBar/down", barDown);
            Logger.recordOutput("Robot/batteryVolts", robot.batteryVolts());
            Logger.recordOutput("Robot/pinpointStatus", robot.pinpointStatusText());
            Logger.recordOutput("Field/RobotComponents", Pose3d.struct,
                    V2Constants.SHOT_TABLE_ENABLED
                            ? v3Components(robot.turret.estimatedAngleDeg(), flywheelSpinRad, barDown ? FLOWER_BAR_SWING_RAD : 0.0,
                                    Double.isNaN(robot.getHoodDeg()) ? V2Constants.HOOD_FLAT_DEG : robot.getHoodDeg())
                            : v2Components(robot.turret.estimatedAngleDeg(), flywheelSpinRad, barDown ? FLOWER_BAR_SWING_RAD : 0.0));
        } catch (Throwable t) {
            fail(t);
        }
    }

    private static void fail(Throwable t) {
        lastError = t.getClass().getSimpleName() + ": " + t.getMessage();
        requestCleanup(); // Never wait for a failed receiver from an ACTIVE control loop.
    }

    // ---- Frames and the 3D model ----

    private static final double M_PER_IN = 0.0254;

    /**
     * Our field frame (centre origin, inches, +X to the audience's right, heading CCW from +X) in
     * AdvantageScope's FTC frame ("Center/Rotated", metres): a +90 deg turn of positions and
     * headings. The same as the sim's AdvantageScopeFrame.pose2d.
     */
    public static Pose2d fieldPose(double xIn, double yIn, double headingRad) {
        return new Pose2d(-yIn * M_PER_IN, xIn * M_PER_IN, new Rotation2d(headingRad + Math.PI / 2.0));
    }

    // The V2 robot model (advantagescope/Robot_BioHORS_V2, from "Main Brobot.step"): the joints
    // step_to_glb_v2.py printed, robot frame inches (+x forward, +y left, +z up). MEASURED FROM CAD.
    public static final double[] TURRET_JOINT_IN = {-0.209, 0.002, 7.931};
    public static final double[] FLYWHEEL_JOINT_IN = {-0.756, 0.002, 11.261};
    public static final double[] FLOWER_BAR_JOINT_IN = {7.483, 0.022, 5.197};
    /** The bar swings this far forward from STOWED (the CAD's pose) to DOWN. CARRIED OVER: V1's
     *  flower mech, the same parts (BiobuzzMatch.FLOWER_BAR_STOWED_RAISE_RAD). */
    public static final double FLOWER_BAR_SWING_RAD = Math.toRadians(90.0) * 0.75 / 0.65;

    /**
     * The model's moving parts ("Field/RobotComponents"): the turret turned {@code turretDeg}
     * (CCW from forward), the flywheel riding it and spun {@code flywheelSpinRad}, and the flower
     * bar swung {@code barRad} forward from stowed.
     */
    public static Pose3d[] v2Components(double turretDeg, double flywheelSpinRad, double barRad) {
        double t = Math.toRadians(turretDeg), c = Math.cos(t), s = Math.sin(t);
        double fx = FLYWHEEL_JOINT_IN[0] - TURRET_JOINT_IN[0], fy = FLYWHEEL_JOINT_IN[1] - TURRET_JOINT_IN[1];
        return new Pose3d[] {
                part(TURRET_JOINT_IN[0], TURRET_JOINT_IN[1], TURRET_JOINT_IN[2], 0.0, t),
                // The flywheel rides the turret: its axle swings about the turret's axis, then it spins
                // about that axle (the ball goes out over its top, so the top moves forward: +spin).
                part(TURRET_JOINT_IN[0] + c * fx - s * fy, TURRET_JOINT_IN[1] + s * fx + c * fy,
                        FLYWHEEL_JOINT_IN[2], flywheelSpinRad, t),
                // Positive about +y swings the bar's top forward and down.
                part(FLOWER_BAR_JOINT_IN[0], FLOWER_BAR_JOINT_IN[1], FLOWER_BAR_JOINT_IN[2], barRad, 0.0)};
    }

    // The adjustable-hood robot (advantagescope/Robot_BioHORS_V3, from "Main Zeke V3.step"): the turret
    // and the flower bar turn where V2's do; the wheel's axle moved a little. MEASURED FROM CAD.
    public static final double[] V3_FLYWHEEL_JOINT_IN = {-0.803, 0.002, 11.314};

    /**
     * The V3 model's moving parts: V2's three, then the hood, which rides the turret and swings about
     * the flywheel's axle (the CAD has it at HOOD_FLAT_DEG). This shooter's ball goes up the wheel's
     * FRONT, so the wheel spins the other way from V2's.
     */
    public static Pose3d[] v3Components(double turretDeg, double flywheelSpinRad, double barRad, double hoodDeg) {
        double t = Math.toRadians(turretDeg), c = Math.cos(t), s = Math.sin(t);
        double fx = V3_FLYWHEEL_JOINT_IN[0] - TURRET_JOINT_IN[0], fy = V3_FLYWHEEL_JOINT_IN[1] - TURRET_JOINT_IN[1];
        double ax = TURRET_JOINT_IN[0] + c * fx - s * fy, ay = TURRET_JOINT_IN[1] + s * fx + c * fy;
        return new Pose3d[] {
                part(TURRET_JOINT_IN[0], TURRET_JOINT_IN[1], TURRET_JOINT_IN[2], 0.0, t),
                part(ax, ay, V3_FLYWHEEL_JOINT_IN[2], -flywheelSpinRad, t),
                part(FLOWER_BAR_JOINT_IN[0], FLOWER_BAR_JOINT_IN[1], FLOWER_BAR_JOINT_IN[2], barRad, 0.0),
                // A steeper hood (fewer degrees) lifts its front: negative about +y.
                part(ax, ay, V3_FLYWHEEL_JOINT_IN[2], Math.toRadians(hoodDeg - V2Constants.HOOD_FLAT_DEG), t)};
    }

    /** How far the V2 bar has swung from the CAD's pose for a V2 servo position, radians: V1's
     *  scale (V1's STOWED 0, V1's DOWN the full swing), through the same pulse, so V2's further-back
     *  stow draws slightly negative and its lower DOWN slightly past the full swing. */
    public static double flowerBarSwingRad(double servoPosition) {
        double down = MechanismConstants.FLOWER_BAR_DOWN, stowed = MechanismConstants.FLOWER_BAR_STOWED;
        double v1 = org.firstinspires.ftc.teamcode.subsystems.V2Constants.flowerBarV1Position(servoPosition);
        return (stowed - v1) / (stowed - down) * FLOWER_BAR_SWING_RAD;
    }

    /** A model part posed at (fwd, left, up) inches: turned pitch about +y, then yaw about +z. */
    private static Pose3d part(double fwd, double left, double up, double pitch, double yaw) {
        return new Pose3d(new Translation3d(fwd * M_PER_IN, left * M_PER_IN, up * M_PER_IN),
                new Rotation3d(0.0, pitch, yaw));
    }
}
