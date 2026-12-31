package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.TwoTipV2Auto;
import org.firstinspires.ftc.teamcode.commands.AutoVolley;
import org.firstinspires.ftc.teamcode.commands.DriveLeg;
import org.firstinspires.ftc.teamcode.commands.V2Commands;
import org.firstinspires.ftc.teamcode.commands.V2Paths;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * A bare OpMode for {@link IvyCommandsTest}: the commands package's pieces on the V2 sim, in the
 * loop every Ivy OpMode follows (follower.update, Scheduler.execute, the robot's own update).
 * At PLAY: shooter on at the auto rpm and the turret forward, then one sequence: a 4-pollen
 * AutoVolley (ready = shooter and turret on target), a DriveLeg 12 in forward, and a DriveLeg 40 in
 * forward with the stuck check on (the test freezes the robot once it starts). Publishes what it saw.
 */
public class IvyCommandsProbe extends LinearOpMode {

    static final String PHASE = "ivycmd.phase";
    static final String FIRE_START_S = "ivycmd.fireStartS";
    static final String FIRE_END_S = "ivycmd.fireEndS";
    static final String GATE_WRONG_TICKS = "ivycmd.gateWrongTicks";
    static final String FEED_WRONG_TICKS = "ivycmd.feedWrongTicks";
    static final String VOLLEY_FIRED = "ivycmd.volleyFired";
    static final String LEG1 = "ivycmd.leg1";
    static final String LEG1_END_X = "ivycmd.leg1EndX";
    static final String LEG2 = "ivycmd.leg2";
    static final String LEG2_START_S = "ivycmd.leg2StartS";
    static final String LEG2_END_S = "ivycmd.leg2EndS";
    /** The probe's start pose, inches / radians: open floor, no field in this sim. SET BY HAND. */
    static final Pose START = new Pose(-30.0, -30.0, 0.0);
    /** The first leg's length, inches. SET BY HAND. */
    static final double LEG1_IN = 12.0;

    @Override
    public void runOpMode() {
        Scheduler.reset();
        BioHorsV2Robot robot = new BioHorsV2Robot(hardwareMap, telemetry);
        ForesightConfig foresight = Constants.foresightConfig();
        Follower follower = Constants.createFollower(hardwareMap, foresight);
        follower.setPose(START);
        robot.gate.setClosed(true);
        waitForStart();
        try {
            ElapsedTime sincePlay = new ElapsedTime();
            AutoVolley volley = new AutoVolley(robot,
                    () -> robot.shooter.isAtTarget() && robot.turret.isOnTarget(), TwoTipV2Auto.VOLLEY, null);
            Pose leg1End = new Pose(START.x() + LEG1_IN, START.y(), START.heading());
            DriveLeg leg1 = DriveLeg.follow(follower,
                    () -> V2Paths.capped(foresight, Paths.line(follower.pose(), leg1End).constant(leg1End.heading()), 0.5))
                    .timeoutS(5.0);
            Pose leg2End = new Pose(leg1End.x() + 40.0, leg1End.y(), leg1End.heading());
            DriveLeg leg2 = DriveLeg.follow(follower,
                    () -> V2Paths.capped(foresight, Paths.line(follower.pose(), leg2End).constant(leg2End.heading()), 0.5))
                    .stuckAfter(() -> TwoTipV2Auto.STUCK_S, () -> TwoTipV2Auto.STUCK_SPEED_IN_PER_S)
                    .holdOnGiveUp();
            Scheduler.schedule(V2Commands.shooterOn(robot, V2Constants.AUTO_SHOOTER_RPM),
                    V2Commands.turretForward(robot),
                    Groups.sequential(volley, leg1, leg2));
            int gateWrong = 0, feedWrong = 0;
            double fireStart = Double.NaN, fireEnd = Double.NaN, leg2Start = Double.NaN, leg2GaveUp = Double.NaN;
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();
                robot.updateMechanisms(false);
                double t = sincePlay.seconds();
                if (volley.firing() && Double.isNaN(fireStart)) fireStart = t;
                if (volley.fired() && Double.isNaN(fireEnd)) fireEnd = t;
                if (volley.active() && volley.firing() == robot.gate.isClosed()) gateWrong++;
                // The autos' own feed, 0.95, written out here on purpose: teleop's 0.65 is too slow for their 1.8 s.
                if (volley.active() && volley.firing()
                        && (robot.intake.getPower() != 0.95 || robot.transfer.getPower() != 0.95)) feedWrong++;
                if (leg2.outcome() == DriveLeg.Outcome.RUNNING && Double.isNaN(leg2Start)) leg2Start = t;
                if (leg2.outcome() == DriveLeg.Outcome.STUCK && Double.isNaN(leg2GaveUp)) leg2GaveUp = t;
                if (leg1.outcome() == DriveLeg.Outcome.ARRIVED && !blackboard.containsKey(LEG1_END_X)) {
                    blackboard.put(LEG1_END_X, follower.pose().x());
                }
                blackboard.put(PHASE, leg2.outcome() == DriveLeg.Outcome.RUNNING ? "LEG2" : "");
                blackboard.put(FIRE_START_S, fireStart);
                blackboard.put(FIRE_END_S, fireEnd);
                blackboard.put(GATE_WRONG_TICKS, gateWrong);
                blackboard.put(FEED_WRONG_TICKS, feedWrong);
                blackboard.put(VOLLEY_FIRED, volley.fired());
                blackboard.put(LEG1, leg1.outcome().name());
                blackboard.put(LEG2, leg2.outcome().name());
                blackboard.put(LEG2_START_S, leg2Start);
                blackboard.put(LEG2_END_S, leg2GaveUp);
            }
        } finally {
            Scheduler.reset();
            robot.stop();
        }
    }
}
