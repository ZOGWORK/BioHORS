package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.aim.AimController;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * V2TeleOp's turret aim, once a loop: our hive's cell plus the bumpers' nudge, led against the
 * robot's motion by the ball's flight time. Locked forward in MANUAL and through an X reset's hold;
 * with no usable pose it holds its last aim (the nudge still offsets it from there). With a good
 * pose it aims at the cell every loop: there is no still-robot hold (removed 2026-12-20, the team:
 * the turret drifted more with it). The hive camera's trim, when it is on, is added to every aim but
 * the two locked forward.
 */
final class TurretAim {
    /** The last aim from a good pose, degrees (forward until there is one). */
    private double lastAimDeg = 0.0;

    /** Aims the turret; sets the frame's reachable, leadDeg and nudgeDeg. */
    void update(BioHorsV2Robot robot, V2TeleOpCommands cmds, TeleopFrame f) {
        Pose pose = f.pose;
        double nudgeDeg = cmds.nudgeDeg;
        boolean reachable = true;
        double leadDeg = 0.0;
        double trimDeg = 0.0;
        // The Camera TeleOp's corrected heading already has the trim in it.
        double cameraTrimDeg = f.hive == null || f.hiveLocalizer != null ? 0.0 : f.hive.trimDeg();
        if (cmds.manual) {
            // MANUAL: locked forward, no tracking, no nudge, no lead, no camera trim.
            robot.turret.setAngleDeg(0.0);
        } else if (cmds.turretResetHolding()) {
            robot.turret.setAngleDeg(0.0);
            lastAimDeg = 0.0;
        } else if (f.searching) {
            // Camera TeleOp with nothing to aim from: sweep for a hive. No shot is READY meanwhile.
            robot.turret.setAngleDeg(f.hiveLocalizer.searchDeg(robot.turret.commandDeg(), f.dt));
            lastAimDeg = robot.turret.commandDeg();
            reachable = false;
        } else if (!f.turretPoseOk) {
            // No usable pose (or a PoseSanity fault with TURRET_AIM_THROUGH_POSE_FAULT off): the
            // turret holds its last aim, and the bumpers still offset it from there.
            trimDeg = cameraTrimDeg;
            reachable = robot.turret.setAngleDeg(lastAimDeg + nudgeDeg + trimDeg);
        } else {
            // Shooting on the move: aim where the cell will be relative to the ball, i.e. ahead
            // of the robot's motion by the flight time. Zero lead while the ball speed is unset.
            double[] target = FieldTargets.cellAimPoint(f.alliance, f.cell);
            double[] aim = AimController.leadAimPoint(pose.x(), pose.y(), f.velocity[0], f.velocity[1],
                    target[0], target[1], V2Constants.BALL_GROUND_SPEED_IN_PER_S);
            double aimDeg = TurretController.angleToTargetDeg(pose.x(), pose.y(), pose.heading(), aim[0], aim[1]);
            leadDeg = Math.toDegrees(AimController.wrap(Math.toRadians(aimDeg - TurretController.angleToTargetDeg(
                    pose.x(), pose.y(), pose.heading(), target[0], target[1]))));
            lastAimDeg = aimDeg;
            trimDeg = cameraTrimDeg;
            reachable = robot.turret.setAngleDeg(aimDeg + nudgeDeg + trimDeg);
        }
        f.nudgeDeg = nudgeDeg;
        f.trimDeg = trimDeg;
        f.reachable = reachable;
        f.leadDeg = leadDeg;
    }
}
