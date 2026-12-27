package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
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
import org.firstinspires.ftc.teamcode.commands.AutoVolley;
import org.firstinspires.ftc.teamcode.commands.DriveLeg;
import org.firstinspires.ftc.teamcode.commands.V2Commands;
import org.firstinspires.ftc.teamcode.commands.V2Paths;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;

import java.util.function.BooleanSupplier;

import static org.firstinspires.ftc.teamcode.auto.V2AutoPoses.*;

/**
 * The V2 two-tip auto: 16 pollen, two tips, with Pedro paths on Ivy (Pedro Pathing's command
 * library, the shared layer in {@code commands/}). The route is in {@link V2AutoPoses}. The turret
 * aims at the alliance's up cell, so the chassis drives the route and never turns to face the hive.
 *
 * The route is one Ivy sequence of {@link State} steps: each step names its state when it starts
 * (for the log, telemetry and the sim tests), starts one thing (a {@link DriveLeg}, an
 * {@link AutoVolley}, a wait) and ends when that thing is done. Every leg is ONE Pedro path with ONE
 * heading rule (tangent, constant, or one linear turn), so the heading changes smoothly or not at
 * all. Two pairs of legs are chained (one Pedro path, no stop between): the step for the first half
 * ends at the join, and the step for the second half waits for the follower.
 *
 * The time checks are {@code Commands.conditional}s on the route: flower 1's volley, flower 0 and
 * the assurance volley each run only with the time they need before the park's reserve; otherwise
 * the route goes straight to the park. The guaranteed park: every loop, before the scheduler runs,
 * the fail-safes (the park's reserve, a drive leg past LEG_TIMEOUT_S or stuck for STUCK_S) are
 * checked, and when one fires a park command is scheduled; it needs the follower, so Ivy interrupts
 * whatever the route is doing (a volley shuts its gate, a leg lets go of the follower).
 *
 * A volley opens the gate only when the robot is standing in a shooting zone for the up cell
 * ({@link V2ShootingZone}), the flywheel is at speed and the turret is on target, and feeds for
 * the volley's time. The hive tips after the 4 preloads (3 nectar are staged in the south cell)
 * and after 8 more into the north cell, so the auto knows which cell is up.
 *
 * Alliance: set with the Choose Alliance OpMode before INIT (RED if never set). BLUE is RED's
 * point mirror.
 */
@Autonomous(name = "🐝 V2 Two Tip", group = "V2", preselectTeleOp = "🐝 Comp TeleOp")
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
     *  travelled only about +-90. MEASURED (the team, 2026-12-13) with the old goBILDA servos; kept with
     *  the Axon until its travel is measured, and no auto needs more.
     *  The chassis turns for the rest. */
    public static double AUTO_TURRET_MAX_DEG = 90.0;
    public static final int PRELOAD = 4;             // SET BY HAND (the team, 2026-12-03)
    public static final int VOLLEY = 4;
    /** Pollen that tip the kick-off cell, with its 3 nectar staged (season table). The second cell, empty,
     *  needs 8: the auto aims all 12 after the preloads at it, 4 of them as the assurance shot. */
    public static final int FIRST_TIP_POLLEN = 3;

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
    private FieldTargets.Cell upCell;
    private int intoUpCell;     // pollen fed into the up cell since it came up
    private int upCellNectar;   // nectar staged in it
    private int volleysSkipped;
    /** The four volleys, for the lights (green while one is ready or firing). */
    private AutoVolley[] volleys = new AutoVolley[0];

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
        upCellNectar = 3;   // SPEC: 3 nectar staged in each hive's up cell
        robot.gate.setClosed(true);
        robot.setHood(V2Constants.HOOD_AUTO_POS);
        if (robot.flowerBar != null) robot.flowerBar.setDown(false);
        publish();
        while (opModeInInit()) {
            // Aimed before PLAY: the first volley fires as soon as the flywheel is up.
            robot.turret.setAngleDeg(clampTurret(V2Commands.turretDegToCell(alliance, upCell, p(START))));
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
        ElapsedTime logLoop = new ElapsedTime();
        double flywheelSpinRad = 0.0;
        // The flywheel runs the whole auto (the volleys only add their boost to the target).
        robot.shooter.setTargetRpm(V2Constants.AUTO_SHOOTER_RPM);
        robot.shooter.setShooterOn(true);
        // The turret first, so each loop it is aimed before a volley checks it is on target (a new
        // step re-aims it as it starts: see enter()). Then the route.
        Scheduler.schedule(V2Commands.turretAim(robot, this::turretDeg));
        Scheduler.schedule(route());
        while (opModeIsActive()) {
            RlogTelemetry.beginLoop();
            follower.update();
            // The guaranteed park, checked before the route moves on, as a trigger.
            if (state != State.TO_PARK && state != State.DONE) {
                String why = failSafe();
                if (why != null) abandonToPark(why);
            }
            Scheduler.execute();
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

    // ------------------------------------------------------------------ the route

    /** The whole auto as one Ivy sequence, from the preload volley to DONE. */
    private Command route() {
        volleys = new AutoVolley[] {volley(), volley(), volley(), volley()};
        return Groups.sequential(
                shoot(State.SHOOT_PRELOADS, volleys[0]),
                // One chained path, no stop between: the turn off the start runs straight on into
                // the sweep (the sweep starts where the turn ends, heading the same way). In the sim
                // it crosses the pollen at about 26 in/s, as the unchained sweep did (25.6), and
                // collects all 4. TO_GARDEN ends as the sweep begins.
                step(State.TO_GARDEN, DriveLeg.follow(follower, () -> Paths.path(
                        capped(curve(here(), V2AutoPoses.TO_GARDEN, GARDEN_SWEEP_START)
                                .heading(turn(h(START.heading()), h(Math.PI))), DRIVE_SPEED),
                        capped(Paths.line(p(GARDEN_SWEEP_START), p(GARDEN_SWEEP_END)).constant(h(Math.PI)),
                                SWEEP_SPEED)))
                        .arriveWhen(() -> follower.pathIndex() >= 1)),
                // The second half of TO_GARDEN's chain, the wall ride: the end is aimed into the
                // wall, so end on progress (or time).
                step(State.SWEEP_GARDEN, Commands.waitUntil(() -> !follower.isBusy()
                        || Math.abs(follower.pose().x() - p(GARDEN_SWEEP_END).x()) <= SWEEP_END_PROGRESS_IN
                        || stateTimer.seconds() >= SWEEP_TIMEOUT_S)),
                // Chained too: the turn out of the corner arrives heading north, and TO_NORTH carries
                // on up the lane from there, forward along its tangent, bending at the top to head
                // north at flower 1; its last few inches turn right 90 deg, so the robot arrives at
                // the north spot facing east: the turret turns about 75 deg right to the north cell,
                // inside what it reaches on the robot. (Turning over the whole leg swung a corner
                // into the hive frame as it crossed above it.)
                step(State.TURN_OUT, DriveLeg.follow(follower, () -> Paths.path(
                        capped(curve(here(), V2AutoPoses.TURN_OUT, TURN_OUT_END)
                                .heading(turn(here().heading(), h(TURN_OUT_END.heading()))), LANE_SPEED),
                        capped(curve(p(TURN_OUT_END), V2AutoPoses.TO_NORTH, NORTH_TURN_START).heading(Interpolator.tangent),
                                DRIVE_SPEED),
                        capped(Paths.line(p(NORTH_TURN_START), p(SCORE_NORTH))
                                .heading(turn(h(NORTH_TURN_START.heading()), h(SCORE_NORTH.heading()))), LANE_SPEED)))
                        .arriveWhen(() -> follower.pathIndex() >= 1)),
                step(State.TO_NORTH, Commands.waitUntil(() -> !follower.isBusy())),   // TURN_OUT's chain
                shoot(State.SHOOT_GARDEN, volleys[1]),
                // Turn left 90 deg where it stands to face flower 1; the bar drops meanwhile (its tip
                // swings on an arc no nearer the flower than once facing it). Facing the flower and
                // the bar down before the drive in.
                step(State.TO_FLOWER, Command.build()
                        .setStart(() -> {
                            flowerBarDown(true);
                            Pose at = here();
                            follower.hold(new Pose(at.x(), at.y(), h(FLOWER_APPROACH.heading())));
                        })
                        .setDone(() -> stateTimer.seconds() >= BAR_DROP_S && (facing(FLOWER_APPROACH.heading())
                                || stateTimer.seconds() >= TURN_TIMEOUT_S))
                        .requiring(follower)),
                step(State.COLLECT_FLOWER, collect(FLOWER_PICKUP)),
                step(State.WAIT_FLOWER, waitFull()),
                orPark(() -> untilPark() >= FLOWER_VOLLEY_TIME_NEEDED_S, "no time for tip 2's volley", Groups.sequential(
                        // Straight back to the spot the garden volley was fired from, turning right 90
                        // deg on the way to face east again: tip 2 goes from the same point and
                        // heading, so the flywheel speed, the hood and the turret's 75 deg stay as they are.
                        step(State.BACK_TO_NORTH, DriveLeg.follow(follower, () -> capped(Paths.line(here(), p(SCORE_NORTH))
                                .heading(turn(here().heading(), h(SCORE_NORTH.heading()))), LANE_SPEED))),
                        shoot(State.SHOOT_FLOWER, volleys[2]),
                        // Flower 0 only with time to collect it and still park in the reserve; else park now.
                        orPark(() -> untilPark() >= LAST_FLOWER_TIME_NEEDED_S, "no time for flower 0", Groups.sequential(
                                // One smooth turn over the whole leg, from facing flower 1 (north) to
                                // facing flower 0 (west). The bar is stowed for the crossing and drops
                                // at the line-up spot.
                                step(State.TO_WEST_FLOWER, DriveLeg.follow(follower, () -> {
                                    flowerBarDown(false);
                                    return capped(curve(here(), V2AutoPoses.TO_WEST_FLOWER, WEST_FLOWER_APPROACH)
                                            .heading(turn(here().heading(), h(Math.PI))), LANE_SPEED);
                                })),
                                // The bar must be down before the drive in.
                                step(State.BAR_DOWN_WEST, Command.build()
                                        .setStart(() -> {
                                            flowerBarDown(true);
                                            follower.hold(here());
                                        })
                                        .setDone(() -> stateTimer.seconds() >= BAR_DROP_S)
                                        .requiring(follower)),
                                step(State.COLLECT_WEST, collect(WEST_FLOWER_PICKUP)),
                                step(State.WAIT_WEST, waitFull()),
                                // The assurance volley only with time for it before the reserve; else
                                // park with them aboard.
                                orPark(() -> untilPark() >= ASSURANCE_TIME_NEEDED_S, "no time for the assurance volley",
                                        Groups.sequential(
                                                step(State.TO_ASSURANCE, DriveLeg.follow(follower, this::assurancePath)),
                                                shoot(State.SHOOT_ASSURANCE, volleys[3]),
                                                park(null))))))));
    }

    /** One route step: names the state (and restarts its timer) as it starts, then runs the body. */
    private Command step(State s, Command body) {
        return Command.build()
                .setStart(() -> {
                    enter(s);
                    body.start();
                })
                .setExecute(body::execute)
                .setDone(body::done)
                .setEnd(body::end)
                .requiring(body.requirements());
    }

    /** A volley step. The volley runs once as it starts too, as the state machine did, so it is
     *  checked for ready in the loop its state starts. Counts the volleys skipped. */
    private Command shoot(State s, AutoVolley v) {
        return Command.build()
                .setStart(() -> {
                    enter(s);
                    v.start();
                    v.execute();
                })
                .setExecute(v::execute)
                .setDone(v::done)
                .setEnd(c -> {
                    v.end(c);
                    if (c == EndCondition.NATURALLY && v.skipped()) volleysSkipped++;
                })
                .requiring(v.requirements());
    }

    /** One volley of {@link #VOLLEY} into the up cell. */
    private AutoVolley volley() {
        return new AutoVolley(robot, V2Commands.autoReadyToShoot(robot, follower, alliance, () -> upCell),
                VOLLEY, this::fed);
    }

    /** A volley's pollen are in: count them toward the up cell. Only the first tip moves the aim:
     *  the preloads tip the kick-off cell and the other comes up. Every later volley goes into that
     *  second cell, its 8 and then 4 more as assurance, so tip 2 does not depend on all 8 landing
     *  (the team, 2026-12-13: a guaranteed 2 tips). */
    private void fed() {
        intoUpCell += VOLLEY;
        if (upCellNectar > 0 && intoUpCell >= FIRST_TIP_POLLEN) {
            upCell = upCell.other();   // the hive tips: the other cell comes up, with no nectar
            intoUpCell = 0;
            upCellNectar = 0;
        }
    }

    /** Slowly straight in to a flower's pickup, intake on; the flower stops the bar short of the
     *  pickup point, so after COLLECT_FLOWER_TIMEOUT_S stop pushing (hold where it is) and move on. */
    private DriveLeg collect(Pose redPickup) {
        return DriveLeg.follow(follower, () -> capped(Paths.line(here(), p(redPickup))
                        .constant(h(redPickup.heading())), PICKUP_SPEED))
                .timeoutS(() -> COLLECT_FLOWER_TIMEOUT_S)
                .holdOnGiveUp();
    }

    /** At a pickup until the hopper is full or the wait ends. */
    private Command waitFull() {
        return Commands.waitUntil(() -> robot.intakeFull.isFull() || stateTimer.seconds() >= FLOWER_WAIT_S);
    }

    /** Back east off the west wall and up the lane west of the hive to the north spot, turning right
     *  the whole way from facing west to facing east (through north: facing up the lane midway), so
     *  it arrives as for the north volleys. Bar stowed for the crossing. */
    private Path assurancePath() {
        flowerBarDown(false);
        double from = here().heading();
        double to = h(SCORE_NORTH.heading());
        double cw = Math.atan2(Math.sin(to - from), Math.cos(to - from));
        if (cw > 0) cw -= 2.0 * Math.PI;   // RED and BLUE alike: clockwise, through facing north (RED)
        return capped(curve(here(), V2AutoPoses.TO_ASSURANCE, SCORE_NORTH).heading(Interpolator.linear(from, from + cw)),
                LANE_SPEED);
    }

    /** Go on with {@code then} only while {@code enoughTime} holds as it is reached; else park now,
     *  published as {@code why}. Decided in the loop the step before it ends, as before. */
    private Command orPark(BooleanSupplier enoughTime, String why, Command then) {
        return Commands.conditional(enoughTime, then, park(why));
    }

    /**
     * The park, then DONE. From wherever it is (the planned route ends at the north spot; the
     * fail-safes and the skips send it from anywhere): out to the lane west of the hive, along it to
     * the park's line, then in to the park, turning once to face east, braking early to stop on the
     * spot ({@link V2Paths#parkLeg}). Bar stowed, intake back to collecting. Never given up.
     *
     * @param why the reason for parking early (published with the time and the state it left), or
     *            null on the planned route
     */
    private Command park(String why) {
        DriveLeg leg = DriveLeg.follow(follower, () -> {
            flowerBarDown(false);
            // Not feeding any more (a volley the park interrupted has shut its own gate).
            robot.intake.setPower(IntakeController.INTAKE_POWER);
            robot.transfer.setPower(V2Constants.TRANSFER_INTAKE_POWER);
            return V2Paths.parkLeg(foresight, alliance, here());
        });
        Command toPark = Command.build()
                .setStart(() -> {
                    if (why != null) {
                        parkReason = why + String.format(java.util.Locale.ROOT, " at %.1f s in %s", matchTimer.seconds(), state);
                    }
                    enter(State.TO_PARK);
                    leg.start();
                })
                .setExecute(leg::execute)
                .setDone(leg::done)
                .setEnd(leg::end)
                .requiring(leg.requirements());
        return Groups.sequential(toPark, step(State.DONE, Commands.instant(this::stopMechanisms)));
    }

    /** The state machine's enter(), what is left of it: the state's name and timer, and the turret
     *  re-aimed for it at once (the turret command ran earlier this loop, for the state before), so
     *  a new state's angle applies in the loop it starts and a volley checks the turret against it,
     *  as before. */
    private void enter(State s) {
        state = s;
        stateTimer.reset();
        robot.turret.setAngleDeg(turretDeg());
    }

    // ------------------------------------------------------------------ the guaranteed park

    /** Seconds until the park's reserve starts (negative once it has). */
    private double untilPark() {
        return V2Commands.secondsUntilParkReserve(matchTimer.seconds());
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

    /** Drop whatever it is doing and drive to the park: the park command needs the follower, so
     *  scheduling it interrupts the route. */
    private void abandonToPark(String why) {
        Scheduler.schedule(park(why));
    }

    /** The park deadline and the stuck fail-safe: the reason to park now, or null. Every loop, before
     *  the scheduler runs (the route's steps then never see a loop the robot should be parking). */
    private String failSafe() {
        if (untilPark() <= 0) return "deadline";
        if (!watchedLeg()) {
            stillTimer.reset();
            lastMovePose = null;
            return null;
        }
        // The chained legs' second halves are watched too, so this is one check across both halves
        // (DriveLeg's own timeout and stuck check see one leg each).
        if (stateTimer.seconds() >= LEG_TIMEOUT_S) return "leg timeout";
        Pose now = here();
        double dt = moveCheckTimer.seconds();
        moveCheckTimer.reset();
        boolean moving = lastMovePose == null || dt <= 0
                || Math.hypot(now.x() - lastMovePose.x(), now.y() - lastMovePose.y()) / dt >= STUCK_SPEED_IN_PER_S
                || Math.abs(AimController.wrap(now.heading() - lastMovePose.heading())) / dt
                        >= Math.toRadians(DriveLeg.STUCK_TURN_DEG_PER_S);
        lastMovePose = now;
        if (moving || !follower.isBusy()) stillTimer.reset();
        return stillTimer.seconds() >= STUCK_S ? "stuck" : null;
    }

    // ------------------------------------------------------------------ mechanisms, every loop

    /** After the commands: the flower bar (Panels edits apply within a loop), the robot's own update
     *  and the lights, green only when ready to shoot (a volley's start condition holds, or it fires). */
    private void mechanisms() {
        Pose pose = follower.pose();
        if (robot.flowerBar != null) robot.flowerBar.update();
        robot.lights.setFault(robot.shooter.encoderFault() || !robot.pinpointReady()
                || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading()));
        robot.updateMechanisms(false);
        boolean green = false;
        for (AutoVolley v : volleys) green |= v.lightReady();
        robot.lights.update(green);
    }

    /** Shooting: aim at the cell from where the robot stands. Driving: hold the turret at the angle it
     *  will need at the next volley's spot, so it is there on arrival and never swings past what it
     *  reaches on the robot. Either way within AUTO_TURRET_MAX_DEG. */
    private double turretDeg() {
        return clampTurret(shooting() ? V2Commands.turretDegToCell(alliance, upCell, follower.pose())
                : nextVolleyTurretDeg());
    }

    private boolean shooting() {
        return state == State.SHOOT_PRELOADS || state == State.SHOOT_GARDEN || state == State.SHOOT_FLOWER
                || state == State.SHOOT_ASSURANCE;
    }

    /** Between volleys: the angle for the next one. Every volley after the preloads is fired from
     *  SCORE_NORTH at the tip-2 cell; after the last, the turret faces forward. */
    private double nextVolleyTurretDeg() {
        if (state.ordinal() >= State.TO_PARK.ordinal()) return 0.0;
        return V2Commands.turretDegToCell(alliance, upCell, p(SCORE_NORTH));
    }

    static double clampTurret(double deg) {
        return Math.max(-AUTO_TURRET_MAX_DEG, Math.min(AUTO_TURRET_MAX_DEG, deg));
    }

    private void flowerBarDown(boolean down) {
        if (robot.flowerBar != null) robot.flowerBar.setDown(down);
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

    // ------------------------------------------------------------------ path helpers

    /** A path capped at a fraction of the robot's top speed. */
    private Path capped(Path path, double speedFraction) {
        return V2Paths.capped(foresight, path, speedFraction);
    }

    /** A Bezier curve from a start (already this alliance's), through the RED control points, to the RED end. */
    private Path curve(Pose start, Pose[] controls, Pose end) {
        return V2Paths.curve(alliance, start, controls, end);
    }

    /** One linear turn from one heading to another, the short way round. */
    static Interpolator turn(double from, double to) {
        return V2Paths.turn(from, to);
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
