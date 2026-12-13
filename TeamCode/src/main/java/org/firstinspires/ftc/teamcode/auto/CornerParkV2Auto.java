package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.PoseHandoff;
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
 * Alliance: set with the Choose Alliance OpMode before INIT (RED if never set); BLUE is RED's point
 * mirror. Points in {@link V2AutoPoses} (CORNER_START, CORNER_PARK).
 */
@Autonomous(name = "🐝 V2 Corner Park", group = "V2", preselectTeleOp = "🐝 V2 TeleOp")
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
            // One straight strafe, facing the field the whole way, braking early to stop on the spot.
            double cap = Math.max(0.05, Math.min(1.0, SPEED)) * Constants.MAX_FORWARD_IN_PER_S;
            follower.follow(Paths.line(start, park).constant(park.heading())
                    .with(foresight.maxVelocityConstraint.at(cap))
                    .with(foresight.maxDecelerationConstraint.at(TwoTipV2Auto.PARK_DECEL_CONSTRAINT)));
            String state = "DRIVING";
            while (opModeIsActive()) {
                follower.update();
                if (state.equals("DRIVING")) {
                    if (!follower.isBusy()) state = "PARKED";
                    else if (timer.seconds() >= PARK_TIMEOUT_S) {
                        follower.hold(follower.pose());
                        state = "TIMED OUT";
                    }
                }
                robot.turret.setAngleDeg(0.0);
                robot.turret.update();
                robot.lights.setFault(!robot.pinpointReady());
                robot.lights.update(false);
                blackboard.put(STATE_KEY, state);
                telemetry.addData("Park", "%s (%.1f s)", state, timer.seconds());
                telemetry.addData("Pose", "%s", follower.pose());
                telemetry.update();
            }
        } finally {
            robot.stop();
            Pose pose = follower.pose();
            if (pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y())) {
                PoseHandoff.save(alliance, pose.x(), pose.y(), pose.heading());
            }
        }
    }
}
