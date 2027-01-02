package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.vision.HiveCamera;
import org.firstinspires.ftc.teamcode.vision.HiveLocalizer;
import org.firstinspires.ftc.teamcode.vision.HiveVision;

/**
 * One V2TeleOp loop's shared values: worked out once by the loop and read by its parts. TurretAim
 * reads the pose and velocity and fills in the turret's fields; DriverScreen and TeleopLog read it
 * all. Every field but {@link #alliance}, {@link #hiveCamera} and {@link #hive} (set once at PLAY) is
 * written every loop before any part reads it.
 *
 * Note the one instant that differs: {@link #pose} is the pose AFTER an X reset this loop, while
 * poseUsable, poseOk, turretPoseOk, cell, distanceIn and velocity were worked out before it (as
 * V2TeleOp always did).
 */
final class TeleopFrame {
    // ----- Time -----
    /** This loop's length, seconds. */
    double dt;

    // ----- Pose -----
    /** The pose, after an X reset this loop (field inches, radians CCW): the Pinpoint's, plus the hive
     *  camera's offset when it is on (not in MANUAL). */
    Pose pose;
    /** The Pinpoint is READY and the pose is a number. */
    boolean poseUsable;
    /** Usable and PoseSanity finds nothing wrong: the shot may be READY. */
    boolean poseOk;
    /** The turret may aim from the pose (poseOk, or usable with TURRET_AIM_THROUGH_POSE_FAULT). */
    boolean turretPoseOk;
    /** The field velocity for the moving-shot lead, in/s: {vx, vy}, smoothed and clamped. */
    double[] velocity;
    /** Turret pivot to the target cell's aim point, inches; NaN with no finite pose. */
    double distanceIn;
    /** The Shot Lab's aim point and hood for this loop (V2Constants.SHOT_MAP_ENABLED), or null and NaN: today's. */
    double[] mapAim;
    double mapHoodDeg = Double.NaN;
    Alliance alliance;
    FieldTargets.Cell cell;

    // ----- Hive camera: both null with V2Constants.HIVE_CAMERA_ENABLED off -----
    HiveCamera hiveCamera;
    HiveVision hive;
    /** The Camera TeleOp's pose from the camera; null in every other teleop. */
    HiveLocalizer hiveLocalizer;
    /** Camera TeleOp: nothing says where the hive is, so the turret is sweeping for it. */
    boolean searching;
    /** Camera TeleOp: the camera has just seen that the cell we aim at is the one that is down. */
    boolean cellDown;

    // ----- Driver -----
    /** V3 Testing TeleOp: the speed the distance asks for, rpm; NaN in every other teleop. */
    double regressionRpm = Double.NaN;
    /** RegressionTeleOp: the driver sets the speed and the hood, to find the shot table's points. */
    boolean findingShots;
    /** Gamepad1's left trigger is held (outtake, or the chassis aim in MANUAL). */
    boolean leftTriggerHeld;
    /** The flower bar is down, so the drive is capped. */
    boolean barDown;

    // ----- Turret -----
    /** The turret can reach this loop's aim. */
    boolean reachable;
    /** The moving-shot lead, degrees, + = left. */
    double leadDeg;
    /** The hive camera's turret trim used this loop, degrees, + = left; 0 without the camera. */
    double trimDeg;
    /** The bumpers' nudge, degrees, + = left. */
    double nudgeDeg;

    // ----- Is the shooter facing the hive (V2TeleOp.checkFacing) -----
    /** How far the shooter points from the aim point, degrees, + = the hive is to its left; NaN when the position
     *  cannot say. */
    double aimErrorDeg = Double.NaN;
    /** Plainly turned away: Y must not shoot. */
    boolean facingAway;
    /** Lined up with the hive. */
    boolean aimed;
    /** Seconds since PLAY when Y was last refused for facing away. */
    double facingAwayAtS = Double.NEGATIVE_INFINITY;

    // ----- Shooter, gate and feed -----
    boolean shooterFault;
    /** The Y volley's gate is open and it feeds. */
    boolean firing;
    /** B left the gate open (and the shooter fault allows it). */
    boolean bGateOpen;
    /** B's toggle is open, whatever the fault. */
    boolean gateToggledOpen;
    /** The PLAY check is still running the intake and transfer. */
    boolean probing;
    /** The shooter is asked for full speed this loop. */
    boolean fullSpeed;
    /** READY: at speed, on target, nothing wrong. */
    boolean ready;

    // ----- Match -----
    /** Seconds since PLAY. */
    double matchS;
    /** Seconds left in teleop. */
    double leftS;

    // ----- Loop timing, milliseconds (for the log) -----
    double logBeginMs, localizationMs, commandsMs, mechanismsMs, cuesMs, telemetryMs;
}
