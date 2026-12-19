package org.firstinspires.ftc.teamcode.zenith;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.auto.TwoTipV2Auto;
import org.firstinspires.ftc.teamcode.commands.AutoVolley;
import org.firstinspires.ftc.teamcode.commands.DriveLeg;
import org.firstinspires.ftc.teamcode.commands.V2Commands;
import org.firstinspires.ftc.teamcode.commands.V2Paths;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;
import org.horizon36596.zenith.ivy.AutoFromFile;
import org.horizon36596.zenith.ivy.ZenithRobot;

import java.util.function.BooleanSupplier;

/**
 * The V2 robot as the Zenith runtime sees it, on Ivy (zenith.json: deploy.commandLibrary "ivy",
 * deploy.robotClass this class). Every OpMode `zenith deploy` writes builds one.
 *
 * It follows the loop in commands/README.md, the one every V2 OpMode follows. Zenith's AutoFromFile
 * calls {@code Scheduler.reset()} first, then each loop {@link #periodic} (the follower), then
 * {@code Scheduler.execute()}, then {@link #afterLoop} (the robot's own update and the lights).
 * Paths are followed by {@link DriveLeg}: done on {@code !follower.isBusy()}, as in every V2 auto,
 * not on Zenith's own FollowPath condition. A turn-in-place step is Zenith's own TurnInPlace, not a
 * DriveLeg, and gets no speed cap from here.
 *
 * The verbs are in {@link V2ZenithCommands}. As in OneTipV2Auto, the turret is aimed at the kick-off
 * cell in INIT and the shooter runs at {@link V2Constants#AUTO_SHOOTER_RPM} from PLAY. The up cell
 * follows TwoTipV2Auto's rule: once the first tip's pollen are in, the other cell comes up.
 *
 * Alliance: the auto file's own ("V2 One Tip (Zenith)" is RED, its -blue file BLUE). When the auto
 * stops, the alliance and the final pose go on the blackboard for the TeleOp.
 */
public class BioHorsV2ZenithRobot implements ZenithRobot, V2ZenithCommands.Volleys {

    /** Same as autos/robot-v2.json kinematics.defaultPathSpeedFraction. PLACEHOLDER, CARRIED OVER from V1's BioHorsZenithRobot. */
    static final double DEFAULT_SPEED_FRACTION = 0.8;

    private BioHorsV2Robot robot;
    private ForesightConfig foresight;
    private Follower follower;
    private Alliance alliance = Alliance.RED;
    private String autoName = "";
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime logLoop = new ElapsedTime();
    private double flywheelSpinRad;

    private FieldTargets.Cell upCell;
    private int intoUpCell;     // pollen fed into the up cell since it came up
    private int upCellNectar;   // nectar staged in it
    private int launched;       // pollen fed this auto
    private AutoVolley volley;  // the volley running or last run (the lights follow it)

    @Override
    public void init(AutoFromFile opMode) {
        alliance = "BLUE".equals(opMode.spec().alliance) ? Alliance.BLUE : Alliance.RED;
        autoName = opMode.spec().name;
        robot = new BioHorsV2Robot(opMode.hardwareMap, opMode.telemetry);
        foresight = Constants.foresightConfig();
        follower = Constants.createFollower(opMode.hardwareMap, foresight);
        upCell = FieldTargets.upCellAtKickoff(alliance);
        upCellNectar = 3;   // SPEC: 3 nectar staged in each hive's up cell (as TwoTipV2Auto)
        robot.gate.setClosed(true);
        robot.setHood(V2Constants.HOOD_AUTO_POS);
        if (robot.flowerBar != null) robot.flowerBar.setDown(false);
    }

    @Override
    public void registerCommands(AutoFromFile opMode) {
        V2ZenithCommands.register(robot, this);
    }

    @Override
    public Follower follower() {
        return follower;
    }

    @Override
    public String runningAlliance() {
        return alliance.name();
    }

    /** BIOBUZZ is point-symmetric about the field centre: the other alliance is a half turn away. */
    @Override
    public Pose mirror(Pose pose) {
        return new Pose(-pose.x(), -pose.y(), pose.heading() + Math.PI);
    }

    @Override
    public double defaultSpeedFraction() {
        return DEFAULT_SPEED_FRACTION;
    }

    /** The V2 autos' speed cap (V2Paths.capped, clamped to [0.05, 1]). */
    @Override
    public Path atSpeed(Path path, double speedFraction) {
        return V2Paths.capped(foresight, path, speedFraction);
    }

    /** A Zenith path step is one {@link DriveLeg}, capped at the step's speed (no early braking: the
     *  park legs' PARK_DECEL_CONSTRAINT is V2Paths.parkLeg's own). Requires the follower (the default
     *  {@code drive()}). A step that starts from "current" is built by Zenith's DeferredPath from the
     *  pose when the step starts, so the path given here already starts where the robot is. */
    @Override
    public Command followPath(Path path, double speedFraction) {
        DriveLeg leg = DriveLeg.follow(follower, () -> atSpeed(path, speedFraction));
        // A step's timeoutS (Zenith's RobotTimeout races the step) or a cancel ends the leg INTERRUPTED,
        // which DriveLeg leaves to its caller: hold where the robot is, as Zenith's own FollowPath does,
        // so the follower stops chasing the path once the routine has moved on. Only a leg that started
        // holds: an end before start must leave the follower alone (commands/README.md).
        boolean[] started = {false};
        return Command.build()
                .requiring(leg.requirements())
                .setStart(() -> { started[0] = true; leg.start(); })
                .setExecute(leg::execute)
                .setDone(leg::done)
                .setEnd(condition -> {
                    leg.end(condition);
                    if (started[0] && condition == EndCondition.INTERRUPTED) follower.hold(follower.pose());   // not SUSPENDED, as Zenith's FollowPath
                    started[0] = false;
                });
    }

    @Override
    public void initLoop(AutoFromFile opMode) {
        // Aimed before PLAY, as in the V2 autos: the first volley fires as soon as the flywheel is up.
        robot.turret.setAngleDeg(turretDeg());
        robot.turret.update();
        if (robot.pinpoint != null) robot.pinpoint.update();
        robot.lights.setFault(!robot.pinpointReady());
        robot.lights.update(false);
        opMode.telemetry.addData("Alliance", "%s (the auto file's own)", alliance);
        opMode.telemetry.addData("Pinpoint", robot.pinpointStatusText());
        opMode.telemetry.addData("Start", "%s", follower.pose());
    }

    @Override
    public void onStart(AutoFromFile opMode) {
        matchTimer.reset();
        logLoop.reset();
        RlogTelemetry.start("Zenith " + autoName, matchTimer::seconds);
        robot.shooter.setTargetRpm(V2Constants.AUTO_SHOOTER_RPM);
        robot.shooter.setShooterOn(true);
    }

    @Override
    public void periodic(AutoFromFile opMode) {
        RlogTelemetry.beginLoop();
        follower.update();
    }

    /** What the commands do not own: the flower bar's servo, the robot's update, the lights, the log. */
    @Override
    public void afterLoop(AutoFromFile opMode) {
        Pose pose = follower.pose();
        if (robot.flowerBar != null) robot.flowerBar.update();
        robot.lights.setFault(robot.shooter.encoderFault() || !robot.pinpointReady()
                || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading()));
        robot.updateMechanisms(false);
        robot.lights.update(volley != null && volley.lightReady());

        opMode.telemetry.addData("Pose", "%s", pose);
        opMode.telemetry.addData("Shooter", "%.0f / %.0f rpm", robot.shooter.getCurrentRpm(), robot.shooter.getTargetRpm());
        opMode.telemetry.addData("Turret", "%.1f deg", robot.turret.commandDeg());
        opMode.telemetry.addData("Up cell", "%s (%d in)", upCell, intoUpCell);
        if (volley != null && volley.skipped()) opMode.telemetry.addData("Volley", "not ready in time, skipped");
        // Zenith's AutoFromFile sends telemetry only in INIT; in PLAY the robot does, every loop, as OneTipV2Auto.
        opMode.telemetry.update();

        double dt = logLoop.seconds();
        logLoop.reset();
        flywheelSpinRad = (flywheelSpinRad + robot.shooter.getCurrentRpm() / 60.0 * 2.0 * Math.PI * dt) % (2.0 * Math.PI);
        RlogTelemetry.recordPose(pose.x(), pose.y(), pose.heading());
        RlogTelemetry.recordV2(robot, flywheelSpinRad);
        RlogTelemetry.record("Auto/launched", launched);
        RlogTelemetry.record("Robot/loopMs", dt * 1000.0);
        RlogTelemetry.record("Match/timeS", matchTimer.seconds());
        RlogTelemetry.endLoop();
    }

    @Override
    public void onStop(AutoFromFile opMode) {
        try {
            if (robot != null) {
                robot.intake.stop();
                robot.transfer.stop();
                robot.gate.setClosed(true);
                robot.shooter.setShooterOn(false);
                robot.turret.setAngleDeg(0.0);
                robot.stop();
            }
            V2Commands.handOffPose(alliance, follower);
        } finally {
            RlogTelemetry.stop();
        }
    }

    // ------------------------------------------------------------------ V2ZenithCommands.Volleys

    @Override
    public BooleanSupplier ready() {
        return V2Commands.autoReadyToShoot(robot, follower, alliance, () -> upCell);
    }

    @Override
    public double turretDeg() {
        return V2Commands.clampAutoTurret(V2Commands.turretDegToCell(alliance, upCell, follower.pose()));
    }

    @Override
    public void started(AutoVolley volley) {
        this.volley = volley;
    }

    /** TwoTipV2Auto's rule: the first tip moves the aim to the other cell; every later volley goes there. */
    @Override
    public void fired(int pieces) {
        launched += pieces;
        intoUpCell += pieces;
        if (upCellNectar > 0 && intoUpCell >= TwoTipV2Auto.FIRST_TIP_POLLEN) {
            upCell = upCell.other();   // the hive tips: the other cell comes up, with no nectar
            intoUpCell = 0;
            upCellNectar = 0;
        }
    }

    // ------------------------------------------------------------------ for tests

    /** Pollen fed by volleys this auto. */
    public int launched() {
        return launched;
    }

    /** The robot's hardware (for tests). */
    public BioHorsV2Robot hardware() {
        return robot;
    }
}
