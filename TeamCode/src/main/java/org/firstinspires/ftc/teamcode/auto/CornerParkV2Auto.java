package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.ivy.Scheduler;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.PoseHandoff;
import org.firstinspires.ftc.teamcode.commands.DriveLeg;
import org.firstinspires.ftc.teamcode.commands.V2Commands;
import org.firstinspires.ftc.teamcode.commands.V2Paths;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;

/**
 * The V2 park-only auto (the team, 2026-12-13): start square in the corner LEFT of the loading zone
 * (as the RED human player on the wall sees it: the north-west corner for RED), strafe right without
 * turning, and park across the zone's LEFT (north) tape line, the mirror of TwoTipV2Auto's park on the
 * right one. No shooting, no intake; the turret stays forward, the flower bar stowed, the gate shut.
 *
 * A guaranteed park like TwoTipV2Auto's: the one leg is given up after PARK_TIMEOUT_S (a robot that
 * cannot get there holds where it is; there is nothing else to do). The pose is handed to the TeleOp.
 *
 * On Ivy (Pedro Pathing's command library), the pilot of the commands package: one
 * {@link DriveLeg} for the strafe, with the turret held forward and the lights run as commands.
 * Same behaviour, state key and telemetry as the hand-written version it replaced.
 *
 * Alliance: set with the Choose Alliance OpMode before INIT (RED if never set); BLUE is RED's point
 * mirror. Points in {@link V2AutoPoses} (CORNER_START, CORNER_PARK).
 */
@Autonomous(name = "🐝 V2 Corner Park", group = "V2", preselectTeleOp = "🐝 Comp TeleOp")
@Configurable
public class CornerParkV2Auto extends LinearOpMode {

    /** Where the state is published for the sim tests: "DRIVING", "PARKED" or "TIMED OUT". */
    public static final String STATE_KEY = "biohors.v2cornerpark.state";

    /** The strafe's speed, a fraction of the robot's top speed. SET FROM SIM: slow and sure. */
    public static double SPEED = 0.5;
    /** The leg is given up after this, seconds: about 1.5 s in the sim. SET FROM SIM. */
    public static double PARK_TIMEOUT_S = 6.0;

    @Override
    public void runOpMode() {
        // Ivy's Scheduler is static: clear whatever an earlier OpMode left in it.
        Scheduler.reset();
        Alliance saved = PoseHandoff.savedAlliance();
        Alliance alliance = saved == null ? Alliance.RED : saved;
        BioHorsV2Robot robot = new BioHorsV2Robot(hardwareMap, telemetry);
        ForesightConfig foresight = Constants.foresightConfig();
        Follower follower = Constants.createFollower(hardwareMap, foresight);
        Pose start = AutoPoses.of(alliance, V2AutoPoses.CORNER_START);
        Pose park = AutoPoses.of(alliance, V2AutoPoses.CORNER_PARK);
        follower.setPose(start);
        robot.gate.setClosed(true);
        robot.turret.setAngleDeg(0.0);
        if (robot.flowerBar != null) robot.flowerBar.setDown(false);
        blackboard.put(STATE_KEY, "INIT");
        try {
            while (opModeInInit()) {
                robot.turret.update();
                if (robot.pinpoint != null) robot.pinpoint.update();
                robot.lights.setFault(!robot.pinpointReady());
                robot.lights.update(false);
                telemetry.addData("Alliance", "%s (change it with the Choose Alliance OpMode)", alliance);
                telemetry.addData("Start", "square in the corner left of the loading zone, facing the field: %s", start);
                telemetry.update();
            }
            if (isStopRequested()) return;
            ElapsedTime timer = new ElapsedTime();
            // One straight strafe, facing the field the whole way, braking early to stop on the spot;
            // given up (holding where it is) after PARK_TIMEOUT_S. The turret stays forward and the
            // lights show only a Pinpoint fault.
            DriveLeg leg = DriveLeg.follow(follower,
                            () -> V2Paths.cappedBraking(foresight, Paths.line(start, park).constant(park.heading()), SPEED))
                    .timeoutS(() -> PARK_TIMEOUT_S)
                    .holdOnGiveUp();
            Scheduler.schedule(leg,
                    V2Commands.turretForward(robot),
                    V2Commands.lights(robot, () -> !robot.pinpointReady(), () -> false));
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();
                robot.turret.update();
                String state = stateOf(leg.outcome());
                blackboard.put(STATE_KEY, state);
                telemetry.addData("Park", "%s (%.1f s)", state, timer.seconds());
                telemetry.addData("Pose", "%s", follower.pose());
                telemetry.update();
            }
        } finally {
            Scheduler.reset();
            robot.stop();
            V2Commands.handOffPose(alliance, follower);
        }
    }

    /** The published state for a leg outcome: "DRIVING", "PARKED" or "TIMED OUT". */
    static String stateOf(DriveLeg.Outcome outcome) {
        switch (outcome) {
            case ARRIVED: return "PARKED";
            case TIMED_OUT: return "TIMED OUT";
            default: return "DRIVING";
        }
    }
}
