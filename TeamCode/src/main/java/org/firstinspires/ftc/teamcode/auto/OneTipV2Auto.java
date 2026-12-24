package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.PoseHandoff;
import org.firstinspires.ftc.teamcode.commands.AutoVolley;
import org.firstinspires.ftc.teamcode.commands.DriveLeg;
import org.firstinspires.ftc.teamcode.commands.V2Commands;
import org.firstinspires.ftc.teamcode.commands.V2Paths;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Locale;
import java.util.Set;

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
 * On Ivy (Pedro Pathing's command library), with the shared commands package. The routine, scheduled
 * at PLAY, is one sequence:
 * <pre>
 *   sequential(
 *     firstToFinish(turretAim(at the cell, clamped), AutoVolley(4 preloads), waitUntil(park reserve)),
 *     park: DriveLeg(V2Paths.parkLeg from here).timeout.stuck .retryUntilArrived  -> DONE
 *   )
 * </pre>
 * Same behaviour, loop for loop, as the hand-written state machine it replaced: the same state key
 * (SHOOT_PRELOADS, TO_PARK, DONE), park reasons, telemetry and log keys.
 *
 * Alliance: set with the Choose Alliance OpMode before INIT (RED if never set). BLUE is RED's
 * point mirror. The end pose goes to the TeleOp through {@link PoseHandoff}.
 */
@Autonomous(name = "🐝 V2 One Tip", group = "V2", preselectTeleOp = "🐝 Comp TeleOp")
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
    private FieldTargets.Cell upCell;
    private AutoVolley volley;
    private boolean skipNoted;
    private String parkReason = "";
    private int parkTries;

    @Override
    public void runOpMode() {
        // Ivy's Scheduler is static: clear whatever an earlier OpMode left in it.
        Scheduler.reset();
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
            robot.turret.setAngleDeg(turretDegAt(p(START)));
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
        Scheduler.schedule(routine());
        while (opModeIsActive()) {
            RlogTelemetry.beginLoop();
            follower.update();
            Scheduler.execute();
            if (volley.skipped() && !skipNoted) {
                skipNoted = true;
                note("volley not ready, skipped");
            }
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

    // ------------------------------------------------------------------ the routine

    /**
     * The whole auto, scheduled once at PLAY: the preload volley (aimed from where the robot stands,
     * dropped at the park reserve), then the park leg, started again until it arrives.
     */
    private Command routine() {
        volley = new AutoVolley(robot, V2Commands.autoReadyToShoot(robot, follower, alliance, () -> upCell),
                TwoTipV2Auto.PRELOAD, null);
        Command shoot = firstToFinish(
                V2Commands.turretAim(robot, () -> turretDegAt(follower.pose())),
                volley,
                Commands.waitUntil(() -> V2Commands.secondsUntilParkReserve(matchTimer.seconds()) <= 0));
        return Groups.sequential(shoot, park());
    }

    /**
     * The two-tip's park leg, from wherever the robot is: out to the lane west of the hive, along it
     * to the park's line, then in, turning once to face east. Bar stowed, turret forward, intake and
     * transfer stopped, gate shut. A leg that times out or gets stuck is started again from there,
     * never given up; on arrival the mechanisms stop (DONE), in the same loop.
     */
    private Command park() {
        DriveLeg leg = DriveLeg.follow(follower, () -> V2Paths.parkLeg(foresight, alliance, follower.pose()))
                .timeoutS(() -> TwoTipV2Auto.LEG_TIMEOUT_S)
                .stuckAfter(() -> TwoTipV2Auto.STUCK_S, () -> TwoTipV2Auto.STUCK_SPEED_IN_PER_S);
        Command retried = leg.retryUntilArrived(outcome -> {
            note(outcome == DriveLeg.Outcome.TIMED_OUT ? "park leg timeout, started again" : "stuck, park started again");
            enter(State.TO_PARK);
        });
        Set<Object> req = new HashSet<>(retried.requirements());
        req.addAll(Arrays.asList(robot.turret, robot.intake, robot.transfer, robot.gate, robot.shooter));
        return Command.build()
                .requiring(req)
                .setStart(() -> {
                    // The volley ended neither fired nor skipped: the park reserve dropped it.
                    if (!volley.fired() && !volley.skipped()) note("deadline");
                    enter(State.TO_PARK);
                    parkOutputs();
                    retried.start();
                })
                .setExecute(() -> {
                    if (state == State.DONE) return;
                    parkOutputs();
                    retried.execute();
                    if (retried.done()) {
                        enter(State.DONE);
                        stopMechanisms();
                    }
                })
                .setDone(retried::done)
                .setEnd(c -> retried.end(c));
    }

    /** Every loop on the way to the park: turret forward, no pickups, gate shut, the auto's rpm. */
    private void parkOutputs() {
        robot.turret.setAngleDeg(0.0);
        robot.shooter.setTargetRpm(V2Constants.AUTO_SHOOTER_RPM);
        robot.intake.stop();
        robot.transfer.stop();
        robot.gate.setClosed(true);
    }

    /**
     * Ivy's race, but done the loop any child is done (Ivy's Race only notices in its own execute,
     * and its parent one loop later), with the children run in the order given (Ivy's Race keeps
     * them in a HashMap). This keeps the volley-to-park handover on the same loop as the state
     * machine it replaced. The child that finished ends NATURALLY, the rest INTERRUPTED.
     */
    private static Command firstToFinish(Command... children) {
        Set<Object> req = new HashSet<>();
        for (Command c : children) req.addAll(c.requirements());
        return Command.build()
                .requiring(req)
                .setStart(() -> {
                    for (Command c : children) c.start();
                })
                .setExecute(() -> {
                    for (Command c : children) if (!c.done()) c.execute();
                })
                .setDone(() -> {
                    for (Command c : children) if (c.done()) return true;
                    return false;
                })
                .setEnd(condition -> {
                    for (Command c : children) {
                        c.end(condition == EndCondition.NATURALLY && c.done() ? EndCondition.NATURALLY : EndCondition.INTERRUPTED);
                    }
                });
    }

    private void note(String why) {
        String at = why + String.format(Locale.ROOT, " at %.1f s in %s", matchTimer.seconds(), state);
        parkReason = parkReason.isEmpty() ? at : parkReason + "; " + at;
    }

    private void enter(State s) {
        state = s;
        stateTimer.reset();
        if (s == State.TO_PARK) {
            parkTries++;
            if (robot.flowerBar != null) robot.flowerBar.setDown(false);
        }
    }

    // ------------------------------------------------------------------ mechanisms, every loop

    /** What the commands do not own: the flower bar's servo, the robot's update and the lights. */
    private void mechanisms() {
        Pose pose = follower.pose();
        if (robot.flowerBar != null) robot.flowerBar.update();
        robot.lights.setFault(robot.shooter.encoderFault() || !robot.pinpointReady()
                || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading()));
        robot.updateMechanisms(false);
        // Green while firing, or waiting with the volley ready to fire (read after the update).
        robot.lights.update(volley.lightReady());
    }

    /** The turret angle at the cell from a pose, clamped to the auto's range. */
    private double turretDegAt(Pose pose) {
        return V2Commands.clampAutoTurret(V2Commands.turretDegToCell(alliance, upCell, pose));
    }

    private void stopMechanisms() {
        robot.intake.stop();
        robot.transfer.stop();
        robot.gate.setClosed(true);
        robot.shooter.setShooterOn(false);
        robot.turret.setAngleDeg(0.0);
    }

    private void finish() {
        Scheduler.reset();
        if (robot != null) {
            stopMechanisms();
            robot.stop();
        }
        V2Commands.handOffPose(alliance, follower);
    }

    private Pose p(Pose red) {
        return AutoPoses.of(alliance, red);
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
