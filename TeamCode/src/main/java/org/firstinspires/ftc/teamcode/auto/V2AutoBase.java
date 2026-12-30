package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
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

import java.util.Locale;
import java.util.function.BooleanSupplier;

/**
 * Everything a V2 auto needs except its route. A new auto extends this and writes two methods:
 * {@link #startPose()}, where the robot is placed, and {@link #routine()}, its steps in order, built from
 * the blocks below. {@link PracticeAuto} is the example to copy.
 *
 * All points are RED, field frame (inches, radians, origin at the field centre, +X toward BLUE, +Y away
 * from the audience, headings CCW from +X). BLUE is mirrored by the blocks. Choose the alliance with
 * the Choose Alliance OpMode before INIT (RED if never set).
 *
 * This class does the rest, the same way in every auto: INIT (turret aimed, gate shut, bar stowed),
 * the shooter on at {@link V2Constants#AUTO_SHOOTER_RPM} from PLAY, the turret on the up cell, the
 * lights, the log, STOP and the pose handed to the TeleOp. And the park: when the routine ends, or at
 * the last {@link TwoTipV2Auto#PARK_RESERVE_S} seconds whatever the robot is doing, it drives to
 * {@link V2AutoPoses#PARK}, starting again if it gets stuck. Do not put the park in the routine.
 *
 * No numbers live here: each is read from TwoTipV2Auto, V2Constants or ScoreCommand.
 */
public abstract class V2AutoBase extends LinearOpMode {

    /** Where the current step's name is published for the sim tests. */
    public static final String STATE_KEY = "biohors.v2autobase.state";
    /** Where what went wrong is published ("" on a clean run). */
    public static final String NOTE_KEY = "biohors.v2autobase.note";

    protected BioHorsV2Robot robot;
    protected Follower follower;
    protected Alliance alliance = Alliance.RED;

    private ForesightConfig foresight;
    private FieldTargets.Cell cell;
    private AutoVolley volley;          // the last one started, for the lights
    private String step = "INIT";
    private String note = "";
    private boolean routineDone;
    private boolean parking;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();

    // ------------------------------------------------------------------ what an auto writes

    /** Where the robot is placed, RED. */
    protected abstract Pose startPose();

    /** The steps, in order, without the park. Called once, at PLAY. */
    protected abstract Command routine();

    // ------------------------------------------------------------------ the blocks

    /** Names a step: the Driver Station and the log show it while {@code body} runs. */
    protected final Command step(String name, Command body) {
        return Command.build()
                .requiring(body.requirements())
                .setStart(() -> {
                    enter(name);
                    body.start();
                })
                .setExecute(body::execute)
                .setDone(body::done)
                .setEnd(body::end);
    }

    /** One after another. */
    protected final Command inOrder(Command... commands) {
        return Groups.sequential(commands);
    }

    /** All at once; ends when the last one ends. Two of them must not move the same mechanism. */
    protected final Command together(Command... commands) {
        return Groups.parallel(commands);
    }

    /** Drives to a RED point from wherever the robot is, turning evenly on the way, at a fraction of top
     *  speed (0 to 1). With no {@code bends} it is a straight line; each bend is a RED point that pulls
     *  the curve toward it. Stuck or too slow (TwoTipV2Auto.STUCK_S, LEG_TIMEOUT_S), it stops there and
     *  the routine goes on. */
    protected final Command drive(double speed, Pose to, Pose... bends) {
        DriveLeg leg = DriveLeg.follow(follower, () -> {
                    Pose from = follower.pose();
                    Path path = bends.length == 0 ? Paths.line(from, AutoPoses.of(alliance, to))
                            : V2Paths.curve(alliance, from, bends, to);
                    return V2Paths.capped(foresight, path.heading(
                            V2Paths.turn(from.heading(), AutoPoses.heading(alliance, to.heading()))), speed);
                })
                .timeoutS(() -> TwoTipV2Auto.LEG_TIMEOUT_S)
                .stuckAfter(() -> TwoTipV2Auto.STUCK_S, () -> TwoTipV2Auto.STUCK_SPEED_IN_PER_S)
                .holdOnGiveUp();
        return Command.build()
                .requiring(leg.requirements())
                .setStart(leg::start)
                .setExecute(leg::execute)
                .setDone(leg::done)
                .setEnd(c -> {
                    leg.end(c);
                    if (leg.outcome() == DriveLeg.Outcome.TIMED_OUT || leg.outcome() == DriveLeg.Outcome.STUCK) {
                        note("drive " + leg.outcome());
                    }
                });
    }

    /** Shoots this many pollen at the cell being aimed at. Waits, stopped, for the shooter and turret;
     *  skipped if never ready, e.g. outside {@link V2ShootingZone}. Leaves the intake collecting. */
    protected final Command shoot(int pollen) {
        AutoVolley v = new AutoVolley(robot, V2Commands.autoReadyToShoot(robot, follower, alliance, () -> cell), pollen, null);
        return Command.build()
                .requiring(v.requirements())
                .setStart(() -> {
                    volley = v;
                    v.start();
                })
                .setExecute(v::execute)
                .setDone(v::done)
                .setEnd(c -> {
                    v.end(c);
                    if (v.skipped()) note("volley skipped");
                });
    }

    /** From now on aim at the other cell: use it right after the volley that tips the hive. */
    protected final Command aimAtOtherCell() {
        return Commands.instant(() -> cell = cell.other());
    }

    /** Intake and transfer on, gate still shut. They stay on. */
    protected final Command intakeOn() {
        return V2Commands.intakeCollect(robot);
    }

    protected final Command intakeOff() {
        return V2Commands.intakeStop(robot);
    }

    /** Flower bar down (true) or stowed. */
    protected final Command flowerBar(boolean down) {
        return V2Commands.flowerBar(robot, down);
    }

    protected final Command waitSeconds(double seconds) {
        ElapsedTime t = new ElapsedTime();
        return Command.build().setStart(t::reset).setDone(() -> t.seconds() >= seconds);
    }

    /** Waits for the condition, then runs the command. Beside a drive in {@link #together}, this is
     *  how something happens part way along a path. A condition that never comes true holds the step
     *  until the park. */
    protected final Command when(BooleanSupplier condition, Command then) {
        return Groups.sequential(Commands.waitUntil(condition), then);
    }

    /** True while the robot is within this many inches of a RED point. */
    protected final BooleanSupplier near(Pose red, double inches) {
        return () -> {
            Pose p = AutoPoses.of(alliance, red), at = follower.pose();
            return Math.hypot(at.x() - p.x(), at.y() - p.y()) <= inches;
        };
    }

    /** True once this many seconds of the auto have passed. */
    protected final BooleanSupplier matchTime(double seconds) {
        return () -> matchTimer.seconds() >= seconds;
    }

    // ------------------------------------------------------------------ the OpMode

    @Override
    public final void runOpMode() {
        Scheduler.reset();   // Ivy's Scheduler is static: clear whatever an earlier OpMode left in it
        Alliance saved = PoseHandoff.savedAlliance();
        alliance = saved == null ? Alliance.RED : saved;
        robot = new BioHorsV2Robot(hardwareMap, telemetry);
        try {
            run();
        } finally {
            Scheduler.reset();
            stopMechanisms();
            robot.stop();
            V2Commands.handOffPose(alliance, follower);
            RlogTelemetry.stop();
        }
    }

    private void run() {
        foresight = Constants.foresightConfig();
        follower = Constants.createFollower(hardwareMap, foresight);
        Pose start = AutoPoses.of(alliance, startPose());
        follower.setPose(start);
        cell = FieldTargets.upCellAtKickoff(alliance);
        robot.gate.setClosed(true);
        robot.setHood(V2Constants.HOOD_AUTO_POS);
        if (robot.flowerBar != null) robot.flowerBar.setDown(false);
        publish();
        while (opModeInInit()) {
            aimTurret(start);
            robot.updateServos();
            if (robot.pinpoint != null) robot.pinpoint.update();
            robot.lights.setFault(!robot.pinpointReady());
            robot.lights.update(false);
            telemetry.addData("Alliance", "%s (change it with the Choose Alliance OpMode)", alliance);
            telemetry.addData("Place the robot at", where(start));
            telemetry.update();
        }
        if (isStopRequested()) return;

        matchTimer.reset();
        RlogTelemetry.start(getClass().getSimpleName(), matchTimer::seconds);
        ElapsedTime logLoop = new ElapsedTime();
        double flywheelSpinRad = 0.0;
        robot.shooter.setTargetRpm(V2Constants.AUTO_SHOOTER_RPM);
        robot.shooter.setShooterOn(true);
        Scheduler.schedule(Groups.sequential(routine(), Commands.instant(() -> routineDone = true)));
        while (opModeIsActive()) {
            RlogTelemetry.beginLoop();
            follower.update();
            // Before the scheduler runs, never from inside a command (commands/README.md).
            boolean reserve = V2Commands.secondsUntilParkReserve(matchTimer.seconds()) <= 0;
            if (!parking && (routineDone || reserve)) startPark(!routineDone);
            if (!parking) aimTurret(follower.pose());
            Scheduler.execute();
            mechanisms();
            publish();
            telemetry.addData("Step", "%s (%.1f s in, %.1f s total)", step, stepTimer.seconds(), matchTimer.seconds());
            telemetry.addData("Pose", where(follower.pose()));
            telemetry.addData("Shooter", "%.0f / %.0f rpm", robot.shooter.getCurrentRpm(), robot.shooter.getTargetRpm());
            if (!note.isEmpty()) telemetry.addData("Note", note);
            telemetry.update();

            double dt = logLoop.seconds();
            logLoop.reset();
            flywheelSpinRad = (flywheelSpinRad + robot.shooter.getCurrentRpm() / 60.0 * 2.0 * Math.PI * dt) % (2.0 * Math.PI);
            Pose now = follower.pose();
            RlogTelemetry.recordPose(now.x(), now.y(), now.heading());
            RlogTelemetry.recordV2(robot, flywheelSpinRad);
            RlogTelemetry.record("Auto/state", step);
            RlogTelemetry.record("Auto/parkReason", note);
            RlogTelemetry.record("Auto/stateS", stepTimer.seconds());
            RlogTelemetry.record("Robot/loopMs", dt * 1000.0);
            RlogTelemetry.record("Match/timeS", matchTimer.seconds());
            RlogTelemetry.endLoop();
        }
    }

    // ------------------------------------------------------------------ the park

    /** Drops the routine and parks, as OneTipV2Auto does: never given up. */
    private void startPark(boolean outOfTime) {
        parking = true;
        if (outOfTime) note("out of time");
        Scheduler.reset();   // does not call end(): everything the routine could have left on is set here
        robot.gate.setClosed(true);
        robot.intake.stop();
        robot.transfer.stop();
        robot.turret.setAngleDeg(0.0);
        robot.shooter.setTargetRpm(V2Constants.AUTO_SHOOTER_RPM);
        if (robot.flowerBar != null) robot.flowerBar.setDown(false);
        volley = null;
        Command leg = DriveLeg.follow(follower, () -> V2Paths.parkLeg(foresight, alliance, follower.pose()))
                .timeoutS(() -> TwoTipV2Auto.LEG_TIMEOUT_S)
                .stuckAfter(() -> TwoTipV2Auto.STUCK_S, () -> TwoTipV2Auto.STUCK_SPEED_IN_PER_S)
                .retryUntilArrived(outcome -> note("park " + outcome + ", started again"));
        Scheduler.schedule(Groups.sequential(step("PARK", leg), step("DONE", Commands.instant(this::stopMechanisms))));
    }

    // ------------------------------------------------------------------ every loop

    /** On the cell, inside the autos' turret range; out of it the turret keeps its last angle. */
    private void aimTurret(Pose from) {
        double deg = V2Commands.turretDegToCell(alliance, cell, from);
        if (Math.abs(deg) <= TwoTipV2Auto.AUTO_TURRET_MAX_DEG) robot.turret.setAngleDeg(deg);
    }

    private void mechanisms() {
        Pose at = follower.pose();
        if (robot.flowerBar != null) robot.flowerBar.update();
        robot.lights.setFault(robot.shooter.encoderFault() || !robot.pinpointReady()
                || !Double.isFinite(at.x()) || !Double.isFinite(at.y()) || !Double.isFinite(at.heading()));
        robot.updateMechanisms(false);
        robot.lights.update(volley != null && volley.lightReady());
    }

    private void stopMechanisms() {
        robot.intake.stop();
        robot.transfer.stop();
        robot.gate.setClosed(true);
        robot.shooter.setShooterOn(false);
        robot.turret.setAngleDeg(0.0);
    }

    private void enter(String name) {
        step = name;
        stepTimer.reset();
    }

    private void note(String what) {
        String at = String.format(Locale.ROOT, "%s at %.1f s in %s", what, matchTimer.seconds(), step);
        note = note.isEmpty() ? at : note + "; " + at;
    }

    private static String where(Pose p) {
        return String.format(Locale.ROOT, "x %.1f, y %.1f, heading %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    private void publish() {
        blackboard.put(STATE_KEY, step);
        blackboard.put(NOTE_KEY, note);
    }
}
