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
 * with no usable pose it holds its last aim (the nudge still offsets it from there). With the robot
 * still it keeps its aim until that moves more than V2Constants.TURRET_HOLD_DEG, so it does not
 * creep with the pose estimate.
 */
final class TurretAim {
    /** The last aim from a good pose, degrees (forward until there is one). */
    private double lastAimDeg = 0.0;
    /** lastAimDeg came from a good pose, so the still-robot hold may keep it. */
    private boolean aimHeld = false;
    /** The heading at the start of the turn-rate window; NaN with no good pose. */
    private double windowHeadingRad = Double.NaN;
    /** Seconds since windowHeadingRad. */
    private double windowS = 0.0;
    /** The turn rate across the last full window, deg/s; infinite until there is one. */
    private double turnDegPerS = Double.POSITIVE_INFINITY;

    /** Aims the turret; sets the frame's reachable, leadDeg and nudgeDeg. */
    void update(BioHorsV2Robot robot, V2TeleOpCommands cmds, TeleopFrame f) {
        Pose pose = f.pose;
        double nudgeDeg = cmds.nudgeDeg;
        boolean reachable = true;
        double leadDeg = 0.0;
        boolean tracking = false;
        if (cmds.manual) {
            // MANUAL: locked forward, no tracking, no nudge, no lead.
            robot.turret.setAngleDeg(0.0);
        } else if (cmds.turretResetHolding()) {
            robot.turret.setAngleDeg(0.0);
            lastAimDeg = 0.0;
            aimHeld = false;
        } else if (!f.turretPoseOk) {
            // No usable pose (or a PoseSanity fault with TURRET_AIM_THROUGH_POSE_FAULT off): the
            // turret holds its last aim, and the bumpers still offset it from there.
            reachable = robot.turret.setAngleDeg(lastAimDeg + nudgeDeg);
        } else {
            tracking = true;
            // Shooting on the move: aim where the cell will be relative to the ball, i.e. ahead
            // of the robot's motion by the flight time. Zero lead while the ball speed is unset.
            double[] target = FieldTargets.cellAimPoint(f.alliance, f.cell);
            double[] aim = AimController.leadAimPoint(pose.x(), pose.y(), f.velocity[0], f.velocity[1],
                    target[0], target[1], V2Constants.BALL_GROUND_SPEED_IN_PER_S);
            double aimDeg = TurretController.angleToTargetDeg(pose.x(), pose.y(), pose.heading(), aim[0], aim[1]);
            leadDeg = Math.toDegrees(AimController.wrap(Math.toRadians(aimDeg - TurretController.angleToTargetDeg(
                    pose.x(), pose.y(), pose.heading(), target[0], target[1]))));
            // Still robot: keep the last aim unless the new one is more than TURRET_HOLD_DEG away,
            // so the turret does not creep with the pose estimate when nothing is moving. The turn
            // rate is measured across TURRET_HOLD_RATE_WINDOW_S, so a loop-to-loop wobble in the
            // heading does not count as a turn.
            if (Double.isNaN(windowHeadingRad)) {
                windowHeadingRad = pose.heading();
                windowS = 0.0;
            } else if (f.dt > 0) {
                windowS += f.dt;
                if (windowS >= V2Constants.TURRET_HOLD_RATE_WINDOW_S) {
                    turnDegPerS = Math.abs(Math.toDegrees(AimController.wrap(pose.heading() - windowHeadingRad))) / windowS;
                    windowHeadingRad = pose.heading();
                    windowS = 0.0;
                }
            }
            boolean still = Math.hypot(f.velocity[0], f.velocity[1]) < V2Constants.TURRET_HOLD_MAX_SPEED_IN_PER_S
                    && turnDegPerS < V2Constants.TURRET_HOLD_MAX_TURN_DEG_PER_S;
            if (still && aimHeld && Math.abs(aimDeg - lastAimDeg) < V2Constants.TURRET_HOLD_DEG) aimDeg = lastAimDeg;
            lastAimDeg = aimDeg;
            aimHeld = true;
            reachable = robot.turret.setAngleDeg(aimDeg + nudgeDeg);
        }
        if (!tracking) {
            // MANUAL, a reset hold or no usable pose: the turn-rate window starts again afterwards.
            windowHeadingRad = Double.NaN;
            turnDegPerS = Double.POSITIVE_INFINITY;
        }
        f.nudgeDeg = nudgeDeg;
        f.reachable = reachable;
        f.leadDeg = leadDeg;
    }
}
