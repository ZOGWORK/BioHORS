package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.teleop.VolleySequence;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.pedropathing.api.Paths;

import org.firstinspires.ftc.teamcode.aim.AimController;
import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.PoseHandoff;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;
import org.firstinspires.ftc.teamcode.zenith.ScoreCommand;

import static org.firstinspires.ftc.teamcode.auto.V2AutoPoses.PARK;
import static org.firstinspires.ftc.teamcode.auto.V2AutoPoses.PARK_LANE_X;
import static org.firstinspires.ftc.teamcode.auto.V2AutoPoses.START;

/**
 * The V2 one-tip auto (the team, 2026-12-13): from {@link TwoTipV2Auto}'s start, the 4 preloads into
 * the kick-off cell exactly as the two-tip fires them (tip 1), then straight to the same park, by the
 * same leg: out to the lane west of the hive, along it, and in to {@link V2AutoPoses#PARK}, facing
 * east across the loading zone's south tape line. No pickups; the flower bar stays stowed.
 *
 * The park is guaranteed as in the two-tip, with the two-tip's numbers (one set to tune in Panels):
 * a volley not ready in time is skipped, the volley is dropped once the park's reserve
 * ({@link TwoTipV2Auto#PARK_RESERVE_S}) begins, and a park leg that runs past
 * {@link TwoTipV2Auto#LEG_TIMEOUT_S} or stops moving for {@link TwoTipV2Auto#STUCK_S} is started
 * again from where the robot is (the park is never given up). Why is logged as Auto/parkReason.
 * The turret stays within {@link TwoTipV2Auto#AUTO_TURRET_MAX_DEG} and faces forward for the park.
 *
 * Alliance: set with the Choose Alliance OpMode before INIT (RED if never set). BLUE is RED's
 * point mirror. The end pose goes to the TeleOp through {@link PoseHandoff}.
 */
@Autonomous(name = "🐝 V2 One Tip", group = "V2", preselectTeleOp = "🐝 V2 TeleOp")
public class OneTipV2Auto extends LinearOpMode {

    /** Where the current state is published for the sim tests and telemetry. */
    public static final String STATE_KEY = "biohors.v2onetip.state";
    /** Where the park's fail-safe reasons are published ("" when nothing went wrong). */
    public static final String PARK_REASON_KEY = "biohors.v2onetip.parkReason";

    public enum State {
        SHOOT_PRELOADS,     // at the start: the 4 preloads tip the kick-off cell
        TO_PARK,            // the two-tip's park leg: lane west of the hive, then in to PARK facing east
        DONE
    }

    private BioHorsV2Robot robot;
    private Follower follower;
    private ForesightConfig foresight;
    private Alliance alliance = Alliance.RED;
    private State state = State.SHOOT_PRELOADS;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime volleyTimer = new ElapsedTime();
    private final ElapsedTime stillTimer = new ElapsedTime();
    private final ElapsedTime moveCheckTimer = new ElapsedTime();
    private Pose lastMovePose;
    private boolean firing;
    private boolean volleyDone;
    private FieldTargets.Cell upCell;
    private String parkReason = "";
    private int parkTries;

    @Override
    public void runOpMode() {
        Alliance saved = PoseHandoff.savedAlliance();
        alliance = saved == null ? Alliance.RED : saved;
        robot = new BioHorsV2Robot(hardwareMap, telemetry);
        try { runRobot(); }
        finally {
            try { finish(); }
            finally { RlogTelemetry.stop(); }
        }
    }

    private void runRobot() {
        foresight = Constants.foresightConfig();
        follower = Constants.createFollower(hardwareMap, foresight);
        follower.setPose(p(START));
        upCell = FieldTargets.upCellAtKickoff(alliance);
        robot.gate.setClosed(true);
        robot.setHood(V2Constants.HOOD_AUTO_POS);
        if (robot.flowerBar != null) robot.flowerBar.setDown(false);
        publish();
        while (opModeInInit()) {
            // Aimed before PLAY, as in the two-tip: the volley fires as soon as the flywheel is up.
            robot.turret.setAngleDeg(TwoTipV2Auto.clampTurret(liveTurretDeg(p(START))));
            robot.turret.update();
            if (robot.pinpoint != null) robot.pinpoint.update();
            robot.lights.setFault(!robot.pinpointReady());
            robot.lights.update(false);
            telemetry.addData("Alliance", "%s (change it with the Choose Alliance OpMode)", alliance);
            telemetry.addData("Start", "%s (the two-tip's start)", p(START));
            telemetry.update();
        }
        if (isStopRequested()) return;
        matchTimer.reset();
        RlogTelemetry.start("OneTipV2Auto", matchTimer::seconds);
        ElapsedTime logLoop = new ElapsedTime();
        double flywheelSpinRad = 0.0;
        robot.shooter.setTargetRpm(V2Constants.AUTO_SHOOTER_RPM);
        robot.shooter.setShooterOn(true);
        enter(State.SHOOT_PRELOADS);
        while (opModeIsActive()) {
            RlogTelemetry.beginLoop();
            follower.update();
            run();
            mechanisms();
            publish();
            telemetry.addData("State", "%s (%.1f s in, %.1f s total)", state, stateTimer.seconds(), matchTimer.seconds());
            telemetry.addData("Pose", "%s", follower.pose());
            telemetry.addData("Shooter", "%.0f / %.0f rpm", robot.shooter.getCurrentRpm(), robot.shooter.getTargetRpm());
            telemetry.addData("Turret", "%.1f deg", robot.turret.commandDeg());
            if (!parkReason.isEmpty()) telemetry.addData("Park", parkReason);
            telemetry.update();

            double dt = logLoop.seconds();
            logLoop.reset();
            flywheelSpinRad = (flywheelSpinRad + robot.shooter.getCurrentRpm() / 60.0 * 2.0 * Math.PI * dt) % (2.0 * Math.PI);
            Pose now = follower.pose();
            RlogTelemetry.recordPose(now.x(), now.y(), now.heading());
            RlogTelemetry.recordV2(robot, flywheelSpinRad);
            RlogTelemetry.record("Auto/state", state.name());
            RlogTelemetry.record("Auto/parkReason", parkReason);
            RlogTelemetry.record("Auto/stateS", stateTimer.seconds());
            RlogTelemetry.record("Robot/loopMs", dt * 1000.0);
            RlogTelemetry.record("Match/timeS", matchTimer.seconds());
            RlogTelemetry.endLoop();
        }
    }

    // ------------------------------------------------------------------ the state machine

    /** Seconds until the park's reserve starts (negative once it has). */
    private double untilPark() {
        return TwoTipV2Auto.AUTO_S - TwoTipV2Auto.PARK_RESERVE_S - matchTimer.seconds();
    }

    private void note(String why) {
        String at = why + String.format(java.util.Locale.ROOT, " at %.1f s in %s", matchTimer.seconds(), state);
        parkReason = parkReason.isEmpty() ? at : parkReason + "; " + at;
    }

    private void run() {
        switch (state) {
            case SHOOT_PRELOADS:
                if (volleyDone) {
                    enter(State.TO_PARK);
                } else if (untilPark() <= 0) {
                    note("deadline");
                    firing = false;
                    enter(State.TO_PARK);
                }
                break;
            case TO_PARK:
                if (!follower.isBusy()) {
                    enter(State.DONE);
                } else if (stateTimer.seconds() >= TwoTipV2Auto.LEG_TIMEOUT_S) {
                    note("park leg timeout, started again");
                    enter(State.TO_PARK);
                } else if (stuck()) {
                    note("stuck, park started again");
                    enter(State.TO_PARK);
                }
                break;
            case DONE:
                break;
        }
    }

    /** Not moving for STUCK_S while the follower still drives (the two-tip's stuck check). */
    private boolean stuck() {
        Pose now = follower.pose();
        double dt = moveCheckTimer.seconds();
        moveCheckTimer.reset();
        boolean moving = lastMovePose == null || dt <= 0
                || Math.hypot(now.x() - lastMovePose.x(), now.y() - lastMovePose.y()) / dt >= TwoTipV2Auto.STUCK_SPEED_IN_PER_S
                || Math.abs(AimController.wrap(now.heading() - lastMovePose.heading())) / dt >= Math.toRadians(20.0);
        lastMovePose = now;
        if (moving) stillTimer.reset();
        return stillTimer.seconds() >= TwoTipV2Auto.STUCK_S;
    }

    private void enter(State s) {
        state = s;
        stateTimer.reset();
        switch (s) {
            case SHOOT_PRELOADS:
                volleyDone = false;
                firing = false;
                volleyTimer.reset();
                break;
            case TO_PARK: {
                // The two-tip's park leg, from wherever the robot is: out to the lane west of the hive,
                // along it to the park's line, then in, turning once to face east. Bar stowed.
                parkTries++;
                lastMovePose = null;
                stillTimer.reset();
                moveCheckTimer.reset();
                if (robot.flowerBar != null) robot.flowerBar.setDown(false);
                Pose at = follower.pose();
                Pose[] controls = {new Pose(PARK_LANE_X, AutoPoses.of(alliance, at).y()), new Pose(PARK_LANE_X, PARK.y())};
                Pose[] pts = new Pose[controls.length + 2];
                pts[0] = at;
                for (int i = 0; i < controls.length; i++) pts[i + 1] = p(controls[i]);
                pts[pts.length - 1] = p(PARK);
                Path leg = Paths.curve(pts).heading(TwoTipV2Auto.turn(at.heading(), h(PARK.heading())));
                double f = Math.max(0.05, Math.min(1.0, TwoTipV2Auto.DRIVE_SPEED));
                follower.follow(leg.with(foresight.maxVelocityConstraint.at(f * Constants.MAX_FORWARD_IN_PER_S))
                        .with(foresight.maxDecelerationConstraint.at(TwoTipV2Auto.PARK_DECEL_CONSTRAINT)));
                break;
            }
            case DONE:
                stopMechanisms();
                break;
        }
    }

    // ------------------------------------------------------------------ mechanisms, every loop

    private void mechanisms() {
        Pose pose = follower.pose();
        boolean shooting = state == State.SHOOT_PRELOADS;
        if (state != State.DONE) {
            // The volley aims from where the robot stands; after it, the turret faces forward.
            robot.turret.setAngleDeg(shooting ? TwoTipV2Auto.clampTurret(liveTurretDeg(pose)) : 0.0);
        }
        if (shooting && !volleyDone) volley(pose);
        // Teleop's volley boost: each pollen after the first leaves with more flywheel behind it, so the
        // last one is not short (the team, 2026-12-13).
        robot.shooter.setTargetRpm(V2Constants.AUTO_SHOOTER_RPM
                + (firing && V2Constants.AUTO_VOLLEY_BOOST ? VolleySequence.boostRpmAt(volleyTimer.seconds()) : 0.0));
        if (robot.flowerBar != null) robot.flowerBar.update();
        if (firing) {
            robot.intake.setPower(V2Constants.INTAKE_FEED_POWER);
            robot.transfer.feed();
        } else if (state == State.SHOOT_PRELOADS) {
            // The preloads stack against the gate, as in the two-tip.
            robot.intake.setPower(IntakeController.INTAKE_POWER);
            robot.transfer.setPower(V2Constants.TRANSFER_INTAKE_POWER);
        } else {
            robot.intake.stop();   // no pickups on the way to the park
            robot.transfer.stop();
        }
        robot.gate.setClosed(!firing);
        robot.lights.setFault(robot.shooter.encoderFault() || !robot.pinpointReady()
                || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading()));
        robot.updateMechanisms(false);
        robot.lights.update(firing || (shooting && !volleyDone && readyToShoot(pose)));
    }

    /** The two-tip's volley condition: stopped, in a legal zone, flywheel and turret on target. */
    private boolean readyToShoot(Pose pose) {
        return !follower.isBusy() && V2ShootingZone.inZone(alliance, upCell, pose)
                && Math.abs(liveTurretDeg(pose)) <= TwoTipV2Auto.AUTO_TURRET_MAX_DEG
                && robot.shooter.isAtTarget() && robot.turret.isOnTarget();
    }

    private double liveTurretDeg(Pose pose) {
        double[] cell = FieldTargets.cellAimPoint(alliance, upCell);
        return TurretController.angleToTargetDeg(pose.x(), pose.y(), pose.heading(), cell[0], cell[1]);
    }

    /** The two-tip's volley: wait until ready (or skip it), then feed for the preloads' time. */
    private void volley(Pose pose) {
        if (!firing) {
            if (readyToShoot(pose)) {
                firing = true;
                volleyTimer.reset();
            } else if (volleyTimer.seconds() >= TwoTipV2Auto.VOLLEY_WAIT_S + ScoreCommand.SPINUP_TIMEOUT_S) {
                note("volley not ready, skipped");
                volleyDone = true;
            }
            return;
        }
        if (volleyTimer.seconds() >= TwoTipV2Auto.PRELOAD * ScoreCommand.FEED_S_PER_PIECE + ScoreCommand.FEED_EXTRA_S) {
            firing = false;
            volleyDone = true;
            robot.intakeFull.emptied();
        }
    }

    private void stopMechanisms() {
        firing = false;
        robot.intake.stop();
        robot.transfer.stop();
        robot.gate.setClosed(true);
        robot.shooter.setShooterOn(false);
        robot.turret.setAngleDeg(0.0);
    }

    private void finish() {
        if (robot != null) {
            stopMechanisms();
            robot.stop();
        }
        if (follower != null) {
            Pose pose = follower.pose();
            if (pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y())) {
                PoseHandoff.save(alliance, pose.x(), pose.y(), pose.heading());
            }
        }
    }

    private Pose p(Pose red) {
        return AutoPoses.of(alliance, red);
    }

    private double h(double red) {
        return AutoPoses.heading(alliance, red);
    }

    private void publish() {
        blackboard.put(STATE_KEY, state.name());
        blackboard.put(PARK_REASON_KEY, parkReason);
    }

    // ------------------------------------------------------------------ for tests

    public State state() {
        return state;
    }

    public int parkTries() {
        return parkTries;
    }
}
