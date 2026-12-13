package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.teleop.VolleySequence;
import com.bylazar.configurables.annotations.Configurable;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aim.AimController;
import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.PoseHandoff;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;
import org.firstinspires.ftc.teamcode.zenith.ScoreCommand;

import static org.firstinspires.ftc.teamcode.auto.V2AutoPoses.*;

/**
 * The V2 two-tip auto: 16 pollen, two tips, with Pedro paths and one state machine. The
 * route is in {@link V2AutoPoses}. The turret aims at the alliance's up cell every loop, so the
 * chassis drives the route and never turns to face the hive.
 *
 * Each {@link State} starts one thing when it is entered (a path, a volley, a wait) and ends when
 * that thing is done or its timeout passes. Every leg is ONE Pedro path with ONE heading rule
 * (tangent, constant, or one linear turn), so the heading changes smoothly or not at all.
 *
 * A volley opens the gate only when the robot is standing in a shooting zone for the up cell
 * ({@link V2ShootingZone}), the flywheel is at speed and the turret is on target, and feeds for
 * the volley's time. The hive tips after the 4 preloads (3 nectar are staged in the south cell)
 * and after 8 more into the north cell, so the auto knows which cell is up.
 *
 * Alliance: set with the Choose Alliance OpMode before INIT (RED if never set). BLUE is RED's
 * point mirror.
 */
@Autonomous(name = "🐝 V2 Two Tip", group = "V2", preselectTeleOp = "🐝 V2 TeleOp")
@Configurable
public class TwoTipV2Auto extends LinearOpMode {

    /** Where the current state is published for the sim tests and telemetry. */
    public static final String STATE_KEY = "biohors.v2auto.state";
    /** Where the reason for an early park is published ("" on the planned route). */
    public static final String PARK_REASON_KEY = "biohors.v2auto.parkReason";

    public static double DRIVE_SPEED = 1.0;          // SET FROM SIM: the long legs at full speed
    public static double LANE_SPEED = 0.85;          // SET FROM SIM: up the lane west of the hive
    public static double SWEEP_SPEED = 0.35;         // SET FROM SIM: along the garden row, every pollen in
    public static double PICKUP_SPEED = 0.25;        // SET BY HAND (the team, V1): slower into the flower
    /** The park leg's Foresight maxDecelerationConstraint, so the robot brakes early and stops on the
     *  park spot instead of overshooting it by about 5 in and backing up (9.1 in of movement in all). SET FROM SIM (2026-12-08):
     *  any value from 0.5 to 60 gave the same sim run, 1000 braked harder; Pedro 3.0.2 does not
     *  document its units. Only the park leg uses it: on the other legs it cost about 2 s. */
    public static double PARK_DECEL_CONSTRAINT = 30.0;
    public static double FLOWER_WAIT_S = 1.2;        // SET FROM SIM: 4 x 0.15 s per pollen, plus margin
    /** The flower stops the bar short of the pickup point: stop pushing after this. SET FROM SIM (V1: 2.5). */
    public static double COLLECT_FLOWER_TIMEOUT_S = 1.5;
    /** The garden wall ride ends once the robot is this close (in x) to GARDEN_SWEEP_END: the end is
     *  aimed into the wall, so the follower never arrives exactly. SET BY HAND (the team, 2026-12-12). */
    public static double SWEEP_END_PROGRESS_IN = 1.0;
    /** ... or after this long in the sweep, whichever comes first. SET BY HAND (2026-12-12): the
     *  sweep takes about 1.1 s in sim; a stuck ride must not eat the match. */
    public static double SWEEP_TIMEOUT_S = 3.0;
    /** The turn in place at the north spot is done within this, degrees. SET FROM SIM. */
    public static double TURN_DONE_DEG = 3.0;
    /** ... or after this long, seconds. SET FROM SIM: a turn that will not settle must not eat the match. */
    public static double TURN_TIMEOUT_S = 1.5;
    public static double VOLLEY_WAIT_S = 2.0;        // PLACEHOLDER: a volley not ready this long is skipped
    public static double BAR_DROP_S = MechanismConstants.FLOWER_BAR_DROP_S;
    // ---- the guaranteed park (the team, 2026-12-13: the park is a ranking point, "no matter what") ----
    /** The auto, seconds. SPEC (game manual): AUTO is 30 s, hard cutoff. */
    public static final double AUTO_S = 30.0;
    /** The last this-many seconds are the park's alone: whatever the robot is doing at 30 minus this,
     *  it drops it and drives to the park. SET BY HAND (the team, 2026-12-13: "save the last 4
     *  seconds for park"). The park leg takes about 2 s in the sim, from anywhere on the route. */
    public static double PARK_RESERVE_S = 4.0;
    /** Flower 0 is gone for only with this much left before the park's reserve: from leaving
     *  flower 1's spot to flower 0's pollen aboard took 5.9 s in the sim. SET FROM SIM (5.9 s + 1.1 s
     *  margin; the team suggested about 10 s left of the 30, the same point). Without it: park. */
    public static double LAST_FLOWER_TIME_NEEDED_S = 7.0;
    /** The assurance volley is fired only with this much left before the reserve once flower 0's
     *  pollen are aboard: back to the north spot and the volley took about 4.3 s in the sim. SET FROM
     *  SIM. Without it the robot parks with them aboard. */
    public static double ASSURANCE_TIME_NEEDED_S = 4.5;
    /** Flower 1's volley (tip 2) is fired only with this much left: back out and the volley, about
     *  2.6 s in the sim. SET FROM SIM. */
    public static double FLOWER_VOLLEY_TIME_NEEDED_S = 3.0;
    /** The stuck fail-safe: a drive leg still going after this, seconds, is given up and the robot
     *  parks. SET FROM SIM: the longest leg takes 2.7 s. */
    public static double LEG_TIMEOUT_S = 5.0;
    /** ... or a drive leg in which the robot has moved less than STUCK_SPEED_IN_PER_S for this long,
     *  seconds. PLACEHOLDER. */
    public static double STUCK_S = 1.0;
    /** Slower than this, inches/s, counts as not moving. PLACEHOLDER. */
    public static double STUCK_SPEED_IN_PER_S = 2.0;
    /** Every auto turret command stays within this either way, degrees: on the robot the turret
     *  travels only about +-90 (the servos about 180 deg in all). MEASURED (the team, 2026-12-13).
     *  The chassis turns for the rest. */
    public static double AUTO_TURRET_MAX_DEG = 90.0;
    public static final int PRELOAD = 4;             // SET BY HAND (the team, 2026-12-03)
    public static final int VOLLEY = 4;
    /** Pollen that tip the kick-off cell, with its 3 nectar staged (season table). The second cell, empty,
     *  needs 8: the auto aims all 12 after the preloads at it, 4 of them as the assurance shot. */
    static final int FIRST_TIP_POLLEN = 3;

    public enum State {
        SHOOT_PRELOADS,     // at the start: tip 1 into the south cell
        TO_GARDEN,          // curve west off the start onto the garden lane
        SWEEP_GARDEN,       // west along the row, side on the wall, intake on: 4 pollen
        TURN_OUT,           // up off the corner, turning from west to north
        TO_NORTH,           // head on up the lane, arriving in front of flower 1 facing east (90 right of it)
        SHOOT_GARDEN,       // 4 into the north cell, the turret about 75 deg right
        TO_FLOWER,          // turn left 90 to face the flower, bar down, where it stands
        COLLECT_FLOWER,     // straight in, slowly, intake on
        WAIT_FLOWER,        // at the pickup until full or the wait ends
        BACK_TO_NORTH,      // straight back out to the same spot, turning right 90 to face east again
        SHOOT_FLOWER,       // 4 more into the north cell from the same spot: tip 2 (the south cell comes up)
        TO_WEST_FLOWER,     // down the lane toward flower 0, bar stowed, turning to face it
        BAR_DOWN_WEST,      // lined up square to flower 0: bar down where it stands
        COLLECT_WEST,       // slowly in, bar down, intake on
        WAIT_WEST,
        TO_ASSURANCE,       // back out and up the lane to the north spot, bar stowed, turning to face east
        SHOOT_ASSURANCE,    // 4 more into the tip-2 cell: the assurance shot, so tip 2 does not hang on all 8 landing
        TO_PARK,            // back west to the loading zone, still facing east, the back just in it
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
    private boolean firing;
    private boolean volleyDone;
    private FieldTargets.Cell upCell;
    private int intoUpCell;     // pollen fed into the up cell since it came up
    private int upCellNectar;   // nectar staged in it
    private int volleysSkipped;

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
        upCellNectar = 3;   // SPEC: 3 nectar staged in each hive's up cell
        robot.gate.setClosed(true);
        robot.setHood(V2Constants.HOOD_AUTO_POS);
        if (robot.flowerBar != null) robot.flowerBar.setDown(false);
        publish();
        while (opModeInInit()) {
            // Aimed before PLAY: the first volley fires as soon as the flywheel is up.
            double[] firstCell = FieldTargets.cellAimPoint(alliance, upCell);
            Pose start = p(START);
            robot.turret.setAngleDeg(clampTurret(TurretController.angleToTargetDeg(start.x(), start.y(), start.heading(), firstCell[0], firstCell[1])));
            robot.turret.update();
            // Refresh the cached device status during INIT, before choosing the fault colour.
            if (robot.pinpoint != null) robot.pinpoint.update();
            robot.lights.setFault(!robot.pinpointReady());
            robot.lights.update(false);
            telemetry.addData("Alliance", "%s (change it with the Choose Alliance OpMode)", alliance);
            telemetry.addData("Start", "%s", p(START));
            telemetry.addData("Flower bar", robot.flowerBar != null ? "found"
                    : "MISSING, no flower pickups: " + robot.flowerBarMissing);
            telemetry.update();
        }
        if (isStopRequested()) return;
        matchTimer.reset();
        // The match log (SolversScope / AdvantageScope), time base the match clock.
        RlogTelemetry.start("TwoTipV2Auto", matchTimer::seconds);
        com.qualcomm.robotcore.util.ElapsedTime logLoop = new com.qualcomm.robotcore.util.ElapsedTime();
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
            telemetry.addData("Up cell", "%s (%d in, %d nectar)", upCell, intoUpCell, upCellNectar);
            telemetry.addData("Shooter", "%.0f / %.0f rpm", robot.shooter.getCurrentRpm(), robot.shooter.getTargetRpm());
            telemetry.addData("Turret", "%.1f deg", robot.turret.commandDeg());
            if (!parkReason.isEmpty()) telemetry.addData("Parked early", parkReason);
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
        return AUTO_S - PARK_RESERVE_S - matchTimer.seconds();
    }

    /** The drive legs the stuck fail-safe watches (the collects press into the flower or the wall
     *  on purpose and have their own timeouts; the park itself is never given up). */
    private boolean watchedLeg() {
        switch (state) {
            case TO_GARDEN: case TURN_OUT: case TO_NORTH: case BACK_TO_NORTH: case TO_WEST_FLOWER: case TO_ASSURANCE:
                return true;
            default:
                return false;
        }
    }

    /** Why the robot went to park early, or "" on the planned route. For telemetry and the log. */
    private String parkReason = "";
    private final ElapsedTime stillTimer = new ElapsedTime();
    private final ElapsedTime moveCheckTimer = new ElapsedTime();
    private Pose lastMovePose;

    /** Drop whatever it is doing and drive to the park. */
    private void abandonToPark(String why) {
        parkReason = why + String.format(java.util.Locale.ROOT, " at %.1f s in %s", matchTimer.seconds(), state);
        firing = false;
        enter(State.TO_PARK);
    }

    /** The park deadline and the stuck fail-safe; true when it sent the robot to park. */
    private boolean failSafes() {
        if (state == State.TO_PARK || state == State.DONE) return false;
        if (untilPark() <= 0) {
            abandonToPark("deadline");
            return true;
        }
        if (!watchedLeg()) {
            stillTimer.reset();
            lastMovePose = null;
            return false;
        }
        if (stateTimer.seconds() >= LEG_TIMEOUT_S) {
            abandonToPark("leg timeout");
            return true;
        }
        Pose now = here();
        double dt = moveCheckTimer.seconds();
        moveCheckTimer.reset();
        boolean moving = lastMovePose == null || dt <= 0
                || Math.hypot(now.x() - lastMovePose.x(), now.y() - lastMovePose.y()) / dt >= STUCK_SPEED_IN_PER_S
                || Math.abs(AimController.wrap(now.heading() - lastMovePose.heading())) / dt >= Math.toRadians(20.0);
        lastMovePose = now;
        if (moving || !follower.isBusy()) stillTimer.reset();
        if (stillTimer.seconds() >= STUCK_S) {
            abandonToPark("stuck");
            return true;
        }
        return false;
    }

    private void run() {
        if (failSafes()) return;
        switch (state) {
            case SHOOT_PRELOADS:
            case SHOOT_GARDEN:
                if (volleyDone) next();
                break;
            case SHOOT_FLOWER:
                // Flower 0 only with time to collect it and still park in the reserve; else park now.
                if (volleyDone) {
                    if (untilPark() >= LAST_FLOWER_TIME_NEEDED_S) enter(State.TO_WEST_FLOWER);
                    else abandonToPark("no time for flower 0");
                }
                break;
            case SHOOT_ASSURANCE:
                if (volleyDone) enter(State.TO_PARK);
                break;
            case TO_FLOWER:
                // Facing the flower and the bar down before the drive in.
                if (stateTimer.seconds() >= BAR_DROP_S && (facing(FLOWER_APPROACH.heading())
                        || stateTimer.seconds() >= TURN_TIMEOUT_S)) next();
                break;
            case BAR_DOWN_WEST:
                // The bar must be down before the drive in.
                if (stateTimer.seconds() >= BAR_DROP_S) next();
                break;
            case COLLECT_FLOWER:
            case COLLECT_WEST:
                if (!follower.isBusy()) {
                    next();
                } else if (stateTimer.seconds() >= COLLECT_FLOWER_TIMEOUT_S) {
                    follower.hold(here());   // the flower stopped the bar short of the pickup: stop pushing
                    next();
                }
                break;
            case WAIT_FLOWER:
                if (robot.intakeFull.isFull() || stateTimer.seconds() >= FLOWER_WAIT_S) {
                    if (untilPark() < FLOWER_VOLLEY_TIME_NEEDED_S) abandonToPark("no time for tip 2's volley");
                    else next();
                }
                break;
            case WAIT_WEST:
                // The assurance volley only with time for it before the reserve; else park with them aboard.
                if (robot.intakeFull.isFull() || stateTimer.seconds() >= FLOWER_WAIT_S) {
                    if (untilPark() >= ASSURANCE_TIME_NEEDED_S) enter(State.TO_ASSURANCE);
                    else abandonToPark("no time for the assurance volley");
                }
                break;
            case SWEEP_GARDEN:
                // The wall ride: the end is aimed into the wall, so end on progress (or time).
                if (!follower.isBusy() || Math.abs(follower.pose().x() - p(GARDEN_SWEEP_END).x()) <= SWEEP_END_PROGRESS_IN
                        || stateTimer.seconds() >= SWEEP_TIMEOUT_S) next();
                break;
            case TO_GARDEN:
            case TURN_OUT:
                // The first half of a chain: done once the follower is on the second half.
                if (follower.pathIndex() >= 1 || !follower.isBusy()) next();
                break;
            case DONE:
                break;
            default:
                if (!follower.isBusy()) next();
        }
    }

    private void enter(State s) {
        state = s;
        stateTimer.reset();
        switch (s) {
            case SHOOT_PRELOADS:
            case SHOOT_GARDEN:
            case SHOOT_FLOWER:
            case SHOOT_ASSURANCE:
                volleyDone = false;
                firing = false;
                volleyTimer.reset();
                break;
            case TO_GARDEN:
                // One chained path, no stop between: the turn off the start runs straight on into
                // the sweep (the sweep starts where the turn ends, heading the same way). In the sim
                // it crosses the pollen at about 26 in/s, as the unchained sweep did (25.6), and
                // collects all 4. run() moves to SWEEP_GARDEN as the sweep begins.
                followChain(
                        capped(curve(TO_GARDEN, GARDEN_SWEEP_START).heading(turn(h(START.heading()), h(Math.PI))),
                                DRIVE_SPEED),
                        capped(Paths.line(p(GARDEN_SWEEP_START), p(GARDEN_SWEEP_END)).constant(h(Math.PI)),
                                SWEEP_SPEED));
                break;
            case SWEEP_GARDEN:
                break;   // the second half of TO_GARDEN's chain
            case TURN_OUT:
                // Chained too: the turn out of the corner arrives heading north, and TO_NORTH carries
                // on up the lane from there, forward along its tangent, bending at the top to head
                // north at flower 1; its last few inches turn right 90 deg, so the robot arrives at
                // the north spot facing east: the turret turns about 75 deg right to the north cell,
                // inside what it reaches on the robot. (Turning over the whole leg swung a corner
                // into the hive frame as it crossed above it.)
                followChain(
                        capped(curve(here(), V2AutoPoses.TURN_OUT, TURN_OUT_END)
                                .heading(turn(here().heading(), h(TURN_OUT_END.heading()))), LANE_SPEED),
                        capped(curve(p(TURN_OUT_END), TO_NORTH, NORTH_TURN_START).heading(Interpolator.tangent),
                                DRIVE_SPEED),
                        capped(Paths.line(p(NORTH_TURN_START), p(SCORE_NORTH))
                                .heading(turn(h(NORTH_TURN_START.heading()), h(SCORE_NORTH.heading()))), LANE_SPEED));
                break;
            case TO_NORTH:
                break;   // the second half of TURN_OUT's chain
            case TO_FLOWER: {
                // Turn left 90 deg where it stands to face flower 1; the bar drops meanwhile (its tip
                // swings on an arc no nearer the flower than once facing it).
                if (robot.flowerBar != null) robot.flowerBar.setDown(true);
                Pose at = here();
                follower.hold(new Pose(at.x(), at.y(), h(FLOWER_APPROACH.heading())));
                break;
            }
            case COLLECT_FLOWER:
                go(Paths.line(here(), p(FLOWER_PICKUP)).constant(h(FLOWER_PICKUP.heading())), PICKUP_SPEED);
                break;
            case WAIT_FLOWER:
                break;
            case BACK_TO_NORTH:
                // Straight back to the spot the garden volley was fired from, turning right 90 deg on
                // the way to face east again: tip 2 goes from the same point and heading, so the
                // flywheel speed, the hood and the turret's 75 deg stay as they are.
                go(Paths.line(here(), p(SCORE_NORTH)).heading(turn(here().heading(), h(SCORE_NORTH.heading()))), LANE_SPEED);
                break;
            case TO_WEST_FLOWER:
                // One smooth turn over the whole leg, from facing flower 1 (north) to facing flower 0
                // (west). The bar is stowed for the crossing and drops at the line-up spot.
                if (robot.flowerBar != null) robot.flowerBar.setDown(false);
                go(curve(TO_WEST_FLOWER, WEST_FLOWER_APPROACH).heading(turn(here().heading(), h(Math.PI))), LANE_SPEED);
                break;
            case BAR_DOWN_WEST:
                if (robot.flowerBar != null) robot.flowerBar.setDown(true);
                follower.hold(here());
                break;
            case COLLECT_WEST:
                go(Paths.line(here(), p(WEST_FLOWER_PICKUP)).constant(h(WEST_FLOWER_PICKUP.heading())), PICKUP_SPEED);
                break;
            case WAIT_WEST:
                break;
            case TO_ASSURANCE: {
                // Back east off the west wall and up the lane west of the hive to the north spot, turning
                // right the whole way from facing west to facing east (through north: facing up the lane
                // midway), so it arrives as for the north volleys. Bar stowed for the crossing.
                if (robot.flowerBar != null) robot.flowerBar.setDown(false);
                double from = here().heading();
                double to = h(SCORE_NORTH.heading());
                double cw = Math.atan2(Math.sin(to - from), Math.cos(to - from));
                if (cw > 0) cw -= 2.0 * Math.PI;   // RED and BLUE alike: clockwise, through facing north (RED)
                go(curve(V2AutoPoses.TO_ASSURANCE, SCORE_NORTH).heading(Interpolator.linear(from, from + cw)), LANE_SPEED);
                break;
            }
            case TO_PARK:
                // From wherever it is (the planned route ends at the north spot; the fail-safes and the
                // skips send it from anywhere): out to the lane west of the hive, along it to the
                // park's line, then in to the park, turning once to face east. Bar stowed.
                if (robot.flowerBar != null) robot.flowerBar.setDown(false);
                {
                    Pose at = here();
                    Pose[] controls = {new Pose(PARK_LANE_X, AutoPoses.of(alliance, at).y()), new Pose(PARK_LANE_X, PARK.y())};
                    goSmooth(curve(controls, PARK).heading(turn(at.heading(), h(PARK.heading()))), DRIVE_SPEED);
                }
                break;
            case DONE:
                stopMechanisms();
                break;
        }
    }

    private void next() {
        State[] all = State.values();
        enter(all[Math.min(state.ordinal() + 1, all.length - 1)]);
    }

    // ------------------------------------------------------------------ mechanisms, every loop

    private void mechanisms() {
        Pose pose = follower.pose();
        boolean shooting0 = state == State.SHOOT_PRELOADS || state == State.SHOOT_GARDEN || state == State.SHOOT_FLOWER
                || state == State.SHOOT_ASSURANCE;
        if (state != State.DONE) {
            // Shooting: aim at the cell from where the robot stands. Driving: hold the turret at the
            // angle it will need at the next volley's spot, so it is there on arrival and never
            // swings past what it reaches on the robot. Either way within AUTO_TURRET_MAX_DEG.
            robot.turret.setAngleDeg(clampTurret(shooting0 ? liveTurretDeg(pose) : nextVolleyTurretDeg()));
        }
        boolean shooting = state == State.SHOOT_PRELOADS || state == State.SHOOT_GARDEN || state == State.SHOOT_FLOWER
                || state == State.SHOOT_ASSURANCE;
        if (shooting && !volleyDone) volley(pose);
        // Teleop's volley boost: each pollen after the first leaves with more flywheel behind it, so the
        // last one is not short (the team, 2026-12-13).
        robot.shooter.setTargetRpm(V2Constants.AUTO_SHOOTER_RPM
                + (firing && V2Constants.AUTO_VOLLEY_BOOST ? VolleySequence.boostRpmAt(volleyTimer.seconds()) : 0.0));
        if (robot.flowerBar != null) robot.flowerBar.update();   // Panels edits apply within a loop
        if (state != State.DONE) {
            if (firing) {
                robot.intake.setPower(V2Constants.INTAKE_FEED_POWER);
                robot.transfer.feed();
            } else {
                // The intake runs all AUTO: pollen come in at every pickup and stack against the gate.
                robot.intake.setPower(IntakeController.INTAKE_POWER);
                robot.transfer.setPower(V2Constants.TRANSFER_INTAKE_POWER);
            }
        }
        robot.gate.setClosed(!firing);
        robot.lights.setFault(robot.shooter.encoderFault() || !robot.pinpointReady()
                || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading()));
        robot.updateMechanisms(false);
        // Green only when ready to shoot: a volley's start condition holds, or the volley is firing.
        robot.lights.update(firing || (shooting && !volleyDone && readyToShoot(pose)));
    }

    /** What a volley waits for: stopped, in a legal zone for the up cell, flywheel and turret on target. */
    private boolean readyToShoot(Pose pose) {
        return !follower.isBusy() && V2ShootingZone.inZone(alliance, upCell, pose)
                && Math.abs(liveTurretDeg(pose)) <= AUTO_TURRET_MAX_DEG
                && robot.shooter.isAtTarget() && robot.turret.isOnTarget();
    }

    /** The turret angle that points at the target cell from a pose, degrees. */
    private double liveTurretDeg(Pose pose) {
        double[] cell = FieldTargets.cellAimPoint(alliance, upCell);
        return TurretController.angleToTargetDeg(pose.x(), pose.y(), pose.heading(), cell[0], cell[1]);
    }

    /** Between volleys: the angle for the next one. Every volley after the preloads is fired from
     *  SCORE_NORTH at the tip-2 cell; after the last, the turret faces forward. */
    private double nextVolleyTurretDeg() {
        if (state.ordinal() >= State.TO_PARK.ordinal()) return 0.0;
        return liveTurretDeg(p(SCORE_NORTH));
    }

    static double clampTurret(double deg) {
        return Math.max(-AUTO_TURRET_MAX_DEG, Math.min(AUTO_TURRET_MAX_DEG, deg));
    }

    /** One volley: wait until ready (or give up), then feed for VOLLEY pieces' time. */
    private void volley(Pose pose) {
        if (!firing) {
            if (readyToShoot(pose)) {
                firing = true;
                volleyTimer.reset();
            } else if (volleyTimer.seconds() >= VOLLEY_WAIT_S + ScoreCommand.SPINUP_TIMEOUT_S) {
                volleysSkipped++;
                volleyDone = true;
            }
            return;
        }
        if (volleyTimer.seconds() >= VOLLEY * ScoreCommand.FEED_S_PER_PIECE + ScoreCommand.FEED_EXTRA_S) {
            firing = false;
            volleyDone = true;
            robot.intakeFull.emptied();
            intoUpCell += VOLLEY;
            // Only the first tip moves the aim: the preloads tip the kick-off cell and the other comes
            // up. Every later volley goes into that second cell, its 8 and then 4 more as assurance,
            // so tip 2 does not depend on all 8 landing (the team, 2026-12-13: a guaranteed 2 tips).
            if (upCellNectar > 0 && intoUpCell >= FIRST_TIP_POLLEN) {
                upCell = upCell.other();   // the hive tips: the other cell comes up, with no nectar
                intoUpCell = 0;
                upCellNectar = 0;
            }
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

    // ------------------------------------------------------------------ path helpers

    /** Follow a path, capped at a fraction of the robot's top speed (see TwoTipStateMachineAuto.go). */
    private void go(Path path, double speedFraction) {
        follower.follow(capped(path, speedFraction));
    }

    /** Follow a leg capped like {@link #go}, braking early into its end (PARK_DECEL_CONSTRAINT). */
    private void goSmooth(Path path, double speedFraction) {
        follower.follow(capped(path, speedFraction).with(foresight.maxDecelerationConstraint.at(PARK_DECEL_CONSTRAINT)));
    }

    /** Follow several legs as one path, with no stop between them. Each leg is given its own speed cap,
     *  but the follower carries some speed across a join (the sweep enters at the turn's speed).
     *  Each leg must start where the one before ends, heading the same way. */
    private void followChain(Path... legs) {
        follower.follow(Paths.path(legs));
    }

    /** A path capped at a fraction of the robot's top speed. */
    private Path capped(Path path, double speedFraction) {
        double f = Math.max(0.05, Math.min(1.0, speedFraction));
        return path.with(foresight.maxVelocityConstraint.at(f * Constants.MAX_FORWARD_IN_PER_S));
    }

    /** A Bezier curve from where the robot is, through the RED control points, to the RED end. */
    private Path curve(Pose[] controls, Pose end) {
        return curve(here(), controls, end);
    }

    /** A Bezier curve from a start (already this alliance's), through the RED control points, to the RED end. */
    private Path curve(Pose start, Pose[] controls, Pose end) {
        Pose[] pts = new Pose[controls.length + 2];
        pts[0] = start;
        for (int i = 0; i < controls.length; i++) pts[i + 1] = p(controls[i]);
        pts[pts.length - 1] = p(end);
        return Paths.curve(pts);
    }

    /** One linear turn from one heading to another, the short way round. */
    static Interpolator turn(double from, double to) {
        return Interpolator.linear(from, from + Math.atan2(Math.sin(to - from), Math.cos(to - from)));
    }

    /** Within TURN_DONE_DEG of a RED heading (this alliance's). */
    private boolean facing(double redHeading) {
        double e = here().heading() - h(redHeading);
        return Math.abs(Math.toDegrees(Math.atan2(Math.sin(e), Math.cos(e)))) <= TURN_DONE_DEG;
    }

    private Pose here() {
        return follower.pose();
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

    public int volleysSkipped() {
        return volleysSkipped;
    }
}
