package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;

/**
 * V2TeleOp's match log (RlogTelemetry: a file on the Control Hub, live on port 5800 while
 * RlogTelemetry.LIVE_SERVER is on): one frame per loop, the robot's own records plus the loop's
 * decisions and how long each stage of the loop took. The log's keys are the team's tools' keys
 * (SolversScope, AdvantageScope layouts): do not rename them.
 */
final class TeleopLog {
    /** The 3D model's flywheel angle, radians, from the measured rpm. */
    private double flywheelSpinRad = 0.0;

    /** Records this loop and closes its frame. */
    void record(BioHorsV2Robot robot, V2TeleOpCommands cmds, TeleopFrame f, double matchTimeS,
                double previousLoggingMs) {
        flywheelSpinRad += robot.shooter.getCurrentRpm() / 60.0 * 2.0 * Math.PI * f.dt;
        flywheelSpinRad %= 2.0 * Math.PI;
        RlogTelemetry.recordPose(f.pose.x(), f.pose.y(), f.pose.heading());
        RlogTelemetry.recordV2(robot, flywheelSpinRad);
        RlogTelemetry.record("Drive/vxInPerS", f.velocity[0]);
        RlogTelemetry.record("Drive/vyInPerS", f.velocity[1]);
        RlogTelemetry.record("Drive/poseOk", f.poseOk);
        RlogTelemetry.record("Turret/leadDeg", f.leadDeg);
        RlogTelemetry.record("Shot/distanceIn", f.distanceIn);
        RlogTelemetry.record("Turret/nudgeDeg", f.nudgeDeg);
        RlogTelemetry.record("Teleop/manual", cmds.manual);
        RlogTelemetry.record("Shooter/fullSpeed", f.fullSpeed);
        RlogTelemetry.record("Shooter/volleyBoostRpm", cmds.volleySequence.boostRpm());
        RlogTelemetry.record("Shot/ready", f.ready);
        RlogTelemetry.record("Shot/cell", f.alliance + " " + f.cell);
        RlogTelemetry.record("Robot/loopMs", f.dt * 1000.0);
        RlogTelemetry.record("Match/timeS", matchTimeS);
        RlogTelemetry.record("Loop/logBeginMs", f.logBeginMs);
        RlogTelemetry.record("Loop/localizationMs", f.localizationMs);
        RlogTelemetry.record("Loop/commandsMs", f.commandsMs);
        RlogTelemetry.record("Loop/mechanismsMs", f.mechanismsMs);
        RlogTelemetry.record("Loop/cuesMs", f.cuesMs);
        RlogTelemetry.record("Loop/telemetryMs", f.telemetryMs);
        RlogTelemetry.record("Loop/previousLoggingMs", previousLoggingMs);
        RlogTelemetry.endLoop();
    }
}
