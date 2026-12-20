package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;

/**
 * One V2TeleOp loop's shared values: worked out once by the loop and read by its parts. TurretAim
 * reads the pose and velocity and fills in the turret's fields; DriverScreen and TeleopLog read it
 * all. Every field but {@link #alliance} (set once at PLAY: it only changes in INIT) is written every
 * loop before any part reads it.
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
    /** The pose, after an X reset this loop (field inches, radians CCW). */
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
    Alliance alliance;
    FieldTargets.Cell cell;

    // ----- Driver -----
    /** Gamepad1's left trigger is held (outtake, or the chassis aim in MANUAL). */
    boolean leftTriggerHeld;
    /** The flower bar is down, so the drive is capped. */
    boolean barDown;

    // ----- Turret -----
    /** The turret can reach this loop's aim. */
    boolean reachable;
    /** The moving-shot lead, degrees, + = left. */
    double leadDeg;
    /** The bumpers' nudge, degrees, + = left. */
    double nudgeDeg;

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
    /** Seconds left in teleop. */
    double leftS;

    // ----- Loop timing, milliseconds (for the log) -----
    double logBeginMs, localizationMs, commandsMs, mechanismsMs, cuesMs, telemetryMs;
}
