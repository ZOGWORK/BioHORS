package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.auto.AutoPoses;
import org.firstinspires.ftc.teamcode.auto.TwoTipV2Auto;
import org.firstinspires.ftc.teamcode.auto.V2AutoPoses;
import org.firstinspires.ftc.teamcode.auto.V2ShootingZone;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.loop.RunResult;
import org.horizon36596.simloop.sim.RlogDecodedCompare;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.psilynx.psikit.core.Logger;

import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.BiConsumer;

/**
 * The V2 two-tip auto (TwoTipV2Auto) run as a BIOBUZZ match: the real OpMode, Pedro follower,
 * turret and mechanisms against BioHorsV2Sim and BiobuzzMatch, stopped at 30 s the way the field
 * stops it. RED twice (identical logs), BLUE once (the mirror scores the same).
 *
 * Each run also writes build/sim/v2-auto-&lt;alliance&gt;.trace.csv, one line a tick, which
 * tools/render_auto_video.py turns into the auto videos.
 */
class V2AutoMatchTest {

    static final double AUTO_PERIOD_S = 30.0;
    static final double TICK_S = OpModeRunner.DEFAULT_TICK_SECONDS;
    static final int ACTIVE_TICKS = (int) Math.round(AUTO_PERIOD_S / TICK_S);
    /** INIT loops before PLAY; the run's times (stateStart, doneAt) count from INIT, so PLAY is at
     *  INIT_TICKS * TICK_S. */
    static final int INIT_TICKS = 25;
    static final double PLAY_AT_S = INIT_TICKS * TICK_S;
    /** The park's reserve: the park leg starts by AUTO_PERIOD_S minus this, match time. SET BY HAND
     *  (the team, 2026-12-13: "save the last 4 seconds for park"), written out here on purpose. */
    static final double PARK_RESERVE_S = 4.0;
    /** TwoTipV2Auto.LAST_FLOWER_TIME_NEEDED_S for a run (through ConfiguredV2Auto), or NaN for the built value. */
    static double lastFlowerTimeNeededS = Double.NaN;
    static final double PARKED_WITHIN_IN = 2.0;   // SET BY HAND: the follower's end tolerance, with margin
    /** A chained leg is entered at least this fast, in/s. SET BY HAND: well above a stop (2-3 in/s). */
    static final double MIN_CHAIN_SPEED_IN_PER_S = 10.0;
    /** The turret's reach on the robot, either way from forward, degrees. MEASURED (the team,
     *  2026-12-13: the servos travel about 180 deg in all). Held over the whole auto, not only in the
     *  volleys: a command past it would park the real turret on its stop and swing it at the volley. */
    static final double MAX_VOLLEY_TURRET_DEG = 90.0;
    /**
     * The guaranteed park (the team, 2026-12-13): the park leg started by 30 - PARK_RESERVE_S (match
     * time), the robot got there before the end, it overlaps the loading zone's tape (a frame corner
     * in the zone) and its frame is clear of the alliance wall at the end.
     */
    static void assertGuaranteedPark(Run run, String label) {
        double parkLeg = run.stateStart("TO_PARK") - PLAY_AT_S;
        assertTrue(parkLeg <= AUTO_PERIOD_S - PARK_RESERVE_S + 1e-9,
                String.format(Locale.ROOT, "%s: the park leg started at %.2f s, after the reserve%n%s", label, parkLeg, run.report));
        assertTrue(run.doneAt() - PLAY_AT_S < AUTO_PERIOD_S, label + ": parked after the end\n" + run.report);
        double sgn = run.end[0] < 0 ? 1 : -1, c = Math.cos(run.end[2]), s = Math.sin(run.end[2]);
        int cornersIn = 0;
        double nearestWall = Double.POSITIVE_INFINITY, minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;
        for (double[] k : new double[][] {{V2AutoPoses.FRONT_IN, 1}, {V2AutoPoses.FRONT_IN, -1},
                {-V2AutoPoses.BACK_IN, 1}, {-V2AutoPoses.BACK_IN, -1}}) {
            double l = k[1] * V2AutoPoses.HALF_WIDTH_IN;
            double cx = sgn * (run.end[0] + k[0] * c - l * s), cy = sgn * (run.end[1] + k[0] * s + l * c);
            if (inLoadingZone(cx, cy)) cornersIn++;
            nearestWall = Math.min(nearestWall, cx - V2AutoPoses.LOADING_ZONE_MIN_X);
            minY = Math.min(minY, cy);
            maxY = Math.max(maxY, cy);
        }
        // Across the zone's south tape line (RED; the right one for a RED human player on the wall),
        // the team's sketch: part of the robot over the line, the rest outside the zone to the south.
        assertTrue(minY < V2AutoPoses.LOADING_ZONE_MIN_Y && maxY > V2AutoPoses.LOADING_ZONE_MIN_Y,
                String.format(Locale.ROOT, "%s: not across the zone's south tape line (y %.1f..%.1f)", label, minY, maxY));
        assertTrue(cornersIn >= 1, label + ": not on the loading zone's tape, ended at " + java.util.Arrays.toString(run.end));
        assertTrue(nearestWall >= 0.5, String.format(Locale.ROOT, "%s: %.2f in from the wall at the end (touching loses the point)", label, nearestWall));
    }

    /** The stuck fail-safe: the robot is held where it is (a defender, a pollen under a wheel) for 3 s
     *  on its way to flower 0. It gives up the leg within STUCK_S and the margin, skips flower 0, and
     *  still parks, in time, on the tape. RED and BLUE. */
    @Test
    void aStuckRobotGivesUpTheLegAndStillParks() throws IOException {
        for (Alliance a : Alliance.values()) {
            // Held through the sim's blocker (after each physics step, before the Pinpoint reads the
            // chassis): the wheels turn, the robot and its odometry pods do not move.
            double[][] held = {null};
            boolean[] holding = {false};
            Run r = run(a, "stuck", false, (sim, seconds) -> {
                holding[0] = seconds >= 17.0 && seconds < 20.0;
                if (holding[0] && held[0] == null) {
                    held[0] = new double[] {sim.drivePlant.getX(), sim.drivePlant.getY(), sim.drivePlant.getHeading()};
                    java.util.function.UnaryOperator<double[]> walls = sim.blocker;
                    sim.blocker = at -> holding[0] ? held[0].clone() : walls == null ? at : walls.apply(at);
                }
            });
            System.out.print("STUCK" + r.report);
            assertEquals("TO_WEST_FLOWER", r.stateAt(17.0), a + ": held on the way to flower 0\n" + r.report);
            assertTrue(r.stateStart("TO_PARK") <= 17.0 + 1.6, a + ": gave up the stuck leg within about STUCK_S\n" + r.report);
            assertTrue(!r.states.contains("BAR_DOWN_WEST"), a + ": went to park, not on to flower 0\n" + r.report);
            assertGuaranteedPark(r, a + " stuck");
            Object reason = OpMode.blackboard.get(TwoTipV2Auto.PARK_REASON_KEY);
            assertTrue(reason instanceof String && ((String) reason).startsWith("stuck"), a + ": the park reason is published: " + reason);
            com.pedropathing.math.Pose park = AutoPoses.of(a, V2AutoPoses.PARK);
            assertTrue(Math.hypot(r.end[0] - park.x(), r.end[1] - park.y()) < PARKED_WITHIN_IN, a + ": ended off the park spot\n" + r.report);
        }
    }

    /** No time for flower 0 (it needs more than is left before the park's reserve; here because the
     *  trip is set to need 11 s, with 10.6 s left after tip 2): the robot parks straight after the tip-2
     *  volley, in time, on the tape. RED and BLUE. */
    @Test
    void withNoTimeForTheLastFlowerItParksStraightAfterTip2() throws IOException {
        lastFlowerTimeNeededS = 11.0;
        try {
            for (Alliance a : Alliance.values()) {
                Run r = run(a, "no-time");
                System.out.print("NO TIME" + r.report);
                assertTrue(!r.states.contains("TO_WEST_FLOWER"), a + ": no flower 0\n" + r.report);
                int shot = r.states.indexOf("SHOOT_FLOWER");
                assertTrue(shot >= 0 && "TO_PARK".equals(r.states.get(shot + 1)), a + ": parks straight after tip 2\n" + r.report);
                assertEquals(2, r.match.tips(), a + ": still 2 tips\n" + r.report);
                assertGuaranteedPark(r, a + " no time");
                Object reason = OpMode.blackboard.get(TwoTipV2Auto.PARK_REASON_KEY);
                assertTrue(reason instanceof String && ((String) reason).startsWith("no time for flower 0"),
                        a + ": the park reason is published: " + reason);
            }
        } finally {
            lastFlowerTimeNeededS = Double.NaN;
        }
    }

    /** Launches (first, last; 1 = the match's first) a run forces to miss, or null. */
    static int[] forcedMisses = null;

    /**
     * A guaranteed 2 tips (the team, 2026-12-13): the 4 preloads tip the first cell (it needs 3), and
     * the 12 after them all go at the second (it needs 8), the last 4 as the assurance shot. When all 8
     * land, tip 2 comes at the 8th and the 4 assurance pollen arrive at a cell that has swung away: the
     * sim counts them missed, all at or after the assurance volley.
     */
    static void assertTwoTipsAssured(Run run, String label) {
        assertEquals(2, run.match.tips(), label + " tips\n" + run.report);
        assertEquals(16, run.match.launched(), label + " launched\n" + run.report);
        assertEquals(12, run.match.scored(), label + ": 4 into tip 1, 8 into tip 2\n" + run.report);
        assertEquals(4, run.match.missed(), label + ": only the 4 assurance pollen, after tip 2\n" + run.report);
        double assuranceAt = run.stateStart("SHOOT_ASSURANCE");
        for (String miss : run.match.missLog()) {
            double t = Double.parseDouble(miss.substring(2, miss.indexOf(' ')));
            assertTrue(t >= assuranceAt, label + ": a miss before the assurance volley: " + miss + "\n" + run.report);
        }
        assertTrue(run.match.tipTimes().get(1) < assuranceAt, label + ": tip 2 before the assurance\n" + run.report);
        assertTrue(run.maxTurretDeg <= MAX_VOLLEY_TURRET_DEG,
                String.format(Locale.ROOT, "%s: turret at %.1f deg%n%s", label, run.maxTurretDeg, run.report));
    }

    /** The assurance shot doing its job: two of the flower volley's pollen fall short (launches 11
     *  and 12), so tip 2 is still 2 short after it, and the assurance volley tips it. RED and BLUE. */
    @Test
    void theAssuranceShotTipsTheSecondCellWhenTwoOfItsEightMiss() throws IOException {
        forcedMisses = new int[] {11, 12};
        try {
            for (Alliance a : Alliance.values()) {
                Run r = run(a, "two-short");
                System.out.print("TWO SHORT" + r.report);
                assertEquals(2, r.match.tips(), a + " tips with 2 of the 8 short\n" + r.report);
                assertTrue(r.match.tipTimes().get(1) >= r.stateStart("SHOOT_ASSURANCE"),
                        a + ": tip 2 came from the assurance volley\n" + r.report);
            }
        } finally {
            forcedMisses = null;
        }
    }
    /** After the park leg ends the robot settles within this, inches. SET BY HAND: without the park braking it was 9.1. */
    static final double MAX_MOVE_AFTER_PARK_IN = 2.5;
    /** V2's flower mech is V1's (its servos sit where V1's did, CAD): frame front, bar tip, inches. */
    static final double FRAME_FRONT_IN = 9.89;    // MEASURED FROM CAD
    static final double BAR_TIP_IN = 14.19;       // APPROX: V1's bar tip (BiobuzzMatch.FLOWER_BAR_TIP_IN)

    @AfterEach
    void clear() {
        OpMode.blackboard.clear();
    }

    static final class Run {
        BiobuzzMatch match;
        Path rlog;
        List<String> states = new ArrayList<>();
        List<Double> stateStarts = new ArrayList<>();
        /** Drive-centre speed, in/s, on the tick each state started (0 for the first). */
        List<Double> stateStartSpeeds = new ArrayList<>();
        /** How far the drive centre moved after the park leg ended (DONE), inches. */
        double movedAfterParkIn;
        int whiteFlashes;
        /** Green means only ready to shoot: ticks green outside a SHOOT_* state (driving between
         *  spots, collecting, parked), ticks the gate was open (a volley firing) without green, and
         *  ticks green at all. */
        int greenOutsideShooting, firingNotGreen, greenTicks;
        /** The turret's largest angle, either way, while the gate was commanded open, degrees (a
         *  volley opens the gate only once the turret is on its command). */
        double maxVolleyTurretDeg;
        /** The turret's largest angle, either way, over the whole auto, degrees. */
        double maxTurretDeg;
        /** How far west (RED; mirrored for BLUE) the drive centre got in the garden sweep, inches. */
        double minSweepX = Double.NaN;
        /** The first few green ticks outside a SHOOT_* state, for the failure message. */
        StringBuilder greenOutsideLog = new StringBuilder();
        double[] end;
        String report;

        double speedEntering(String state) {
            int i = states.indexOf(state);
            return i < 0 ? Double.NaN : stateStartSpeeds.get(i);
        }

        /** When a state was first entered, seconds; NaN if it never ran. */
        double stateStart(String state) {
            int k = states.indexOf(state);
            return k < 0 ? Double.NaN : stateStarts.get(k);
        }

        double doneAt() {
            int i = states.indexOf("DONE");
            return i < 0 ? Double.NaN : stateStarts.get(i);
        }

        /** The collect legs, where pressing on a wall is intended (the team, 2026-12-12): the garden
         *  wall ride, and each flower collect, where the down bar meets the wall behind the flower. */
        static final java.util.Set<String> WALL_OK_STATES = new java.util.HashSet<>(java.util.Arrays.asList(
                "SWEEP_GARDEN", "COLLECT_FLOWER", "WAIT_FLOWER", "COLLECT_WEST", "WAIT_WEST"));

        /** The state running at t (s), or null. */
        String stateAt(double t) {
            String at = null;
            for (int i = 0; i < states.size(); i++) if (stateStarts.get(i) <= t + 1e-9) at = states.get(i);
            return at;
        }

        /** Contacts other than the intended ones: the flower collects (BiobuzzMatch) and a wall only
         *  during a collect leg (WALL_OK_STATES). Any other wall contact, or a structure, still counts. */
        List<String> unintendedContacts() {
            List<String> out = new ArrayList<>();
            for (String c : match.unintendedContacts()) {
                java.util.regex.Matcher m = java.util.regex.Pattern.compile("^wall @([0-9.]+)s").matcher(c);
                if (m.find() && WALL_OK_STATES.contains(stateAt(Double.parseDouble(m.group(1))))) continue;
                out.add(c);
            }
            return out;
        }

        /** How many wall contacts there were during the garden sweep (the ride should press). */
        long gardenWallContacts() {
            return match.unintendedContacts().stream().filter(c -> c.startsWith("wall @")
                    && "SWEEP_GARDEN".equals(stateAt(Double.parseDouble(c.substring(6, c.indexOf('s', 6)))))).count();
        }
    }

    @Test
    void tipsTwiceAssuredAsRedAndBlue() throws IOException {
        Run red1 = run(Alliance.RED, "run1");
        Run red = run(Alliance.RED, "");
        Run blue = run(Alliance.BLUE, "");
        System.out.print(red.report + blue.report);

        assertTwoTipsAssured(red, "RED");
        assertTwoTipsAssured(blue, "BLUE");
        for (double t : red.match.tipTimes()) {
            assertTrue(t + 4.0 <= 38.0, "tip at " + t + " s completes after TELEOP starts");
        }
        List<String> expected = new ArrayList<>();
        for (TwoTipV2Auto.State s : TwoTipV2Auto.State.values()) expected.add(s.name());
        assertEquals(expected, red.states, "every state ran, in order\n" + red.report);
        assertTrue(red.doneAt() < AUTO_PERIOD_S, "parked at " + red.doneAt() + " s\n" + red.report);
        for (Run run : new Run[] {red, blue}) {
            com.pedropathing.math.Pose park = AutoPoses.of(run == red ? Alliance.RED : Alliance.BLUE, V2AutoPoses.PARK);
            double off = Math.hypot(run.end[0] - park.x(), run.end[1] - park.y());
            assertTrue(off < PARKED_WITHIN_IN, String.format(Locale.ROOT, "ended %.1f in from the park spot%n%s", off, run.report));
            // Parked a little into the alliance's loading zone (RED's, or its point mirror for BLUE):
            // at least one frame corner inside it, the drive centre outside it.
            int cornersIn = 0;
            double sgn = run == red ? 1 : -1, c = Math.cos(run.end[2]), s = Math.sin(run.end[2]);
            for (double[] k : new double[][] {{V2AutoPoses.FRONT_IN, 1}, {V2AutoPoses.FRONT_IN, -1},
                    {-V2AutoPoses.BACK_IN, 1}, {-V2AutoPoses.BACK_IN, -1}}) {
                double l = k[1] * V2AutoPoses.HALF_WIDTH_IN;
                if (inLoadingZone(sgn * (run.end[0] + k[0] * c - l * s), sgn * (run.end[1] + k[0] * s + l * c))) cornersIn++;
            }
            assertTrue(cornersIn >= 1, "no part of the robot in the loading zone, ended at " + java.util.Arrays.toString(run.end));
            assertGuaranteedPark(run, run == red ? "RED" : "BLUE");
            assertTrue(!inLoadingZone(sgn * run.end[0], sgn * run.end[1]), "parked too far in: the centre is in the loading zone");
            // Facing across toward the hive (east for RED, west for BLUE), within 10 deg.
            double toHiveSide = run == red ? 0.0 : Math.PI;
            assertTrue(Math.abs(Math.IEEEremainder(run.end[2] - toHiveSide, 2 * Math.PI)) < Math.toRadians(10),
                    "not facing the hive's side at the end: " + java.util.Arrays.toString(run.end));
            assertEquals(0, run.whiteFlashes, "no white shooting flashes\n" + run.report);
            assertTrue(run.match.feedTicks() > 0, "the gate never opened\n" + run.report);
            assertTrue(run.match.offSpotGateOpens().isEmpty(), "gate opened outside a shooting zone: "
                    + run.match.offSpotGateOpens() + "\n" + run.report);
            assertTrue(run.match.offSpotLaunches().isEmpty(), "launched outside a shooting zone: "
                    + run.match.offSpotLaunches() + "\n" + run.report);
            assertTrue(run.match.barUpIntoFlower().isEmpty(), "drove in to the flower before the bar was down: "
                    + run.match.barUpIntoFlower());
            assertTrue(run.unintendedContacts().isEmpty(), "contact: " + run.unintendedContacts() + "\n" + run.report);
            assertTrue(run.gardenWallContacts() > 0, "the garden sweep rides the south wall (pressed flat)\n" + run.report);

            // Smooth driving: the chained legs flow into each other instead of stopping (unchained,
            // the robot was down to 2-3 in/s at each), and the park leg stops on the spot instead
            // of overshooting and backing up (without the park braking it moved 9.1 in after arriving).
            for (String chained : new String[] {"SWEEP_GARDEN", "TO_NORTH"}) {
                assertTrue(run.speedEntering(chained) > MIN_CHAIN_SPEED_IN_PER_S, String.format(Locale.ROOT,
                        "stopped before %s: %.1f in/s%n%s", chained, run.speedEntering(chained), run.report));
            }
            assertTrue(run.movedAfterParkIn < MAX_MOVE_AFTER_PARK_IN, String.format(Locale.ROOT,
                    "moved %.1f in after the park leg ended (overshoot and back)%n%s", run.movedAfterParkIn, run.report));
            // Green means only ready to shoot (the team, 2026-12-12): never while driving between
            // spots, collecting or parked (only in a volley's state), always while a volley fires,
            // and seen at all. (The old full-hopper green was on for most of the drives.)
            assertEquals(0, run.greenOutsideShooting, "green outside a SHOOT_ state:" + run.greenOutsideLog + "\n" + run.report);
            assertEquals(0, run.firingNotGreen, "the gate open (firing) without green\n" + run.report);
            // The team, 2026-12-12: on the robot the turret does not get much past 90 deg either way,
            // so every auto volley is fired with the turret within 95 deg of forward.
            assertTrue(run.maxVolleyTurretDeg <= MAX_VOLLEY_TURRET_DEG,
                    String.format(Locale.ROOT, "turret at %.1f deg in a volley%n%s", run.maxVolleyTurretDeg, run.report));
            assertTrue(run.greenTicks > 0, "never green: no volley was ready\n" + run.report);
        }

        List<RlogDecodedCompare.Mismatch> diff = RlogDecodedCompare.compare(red1.rlog, red.rlog);
        assertTrue(diff.isEmpty(), "two RED runs logged differently: " + RlogDecodedCompare.summarise(diff));

        assertEquals(red.match.scored(), blue.match.scored(), "BLUE should score what RED scores\n" + blue.report);
        assertEquals(red.match.tips(), blue.match.tips(), "BLUE tips\n" + blue.report);
        assertEquals(expected, blue.states, "BLUE states\n" + blue.report);
    }

    /**
     * The same auto in physics mode: every shot is a real ball into the physics hive, at the auto's
     * V2Constants.AUTO_SHOOTER_RPM and hood (V2HoodSweepTest), with the V2 grip (ShotModel.V2_GRIP_EFFICIENCY). Writes build/sim/v2-auto-&lt;alliance&gt;-physics.rlog
     * for AdvantageScope (Robot_BioHORS_V2 model). At V1's 3100 rpm every shot overshoots (0 of 16).
     */
    @Test
    void physicsTipsTwiceAssuredAsRedAndBlue() throws IOException {
        double savedGrip = ShotModel.GRIP_EFFICIENCY;
        boolean savedBoost = V2Constants.AUTO_VOLLEY_BOOST;
        ShotModel.GRIP_EFFICIENCY = ShotModel.V2_GRIP_EFFICIENCY;   // the V2 shooter's grip (from the robot)
        // The sim flywheel has no per-shot dip for the boost to make up, so with it the later pollen of
        // the north volleys fly long here (0 of 8). The robot needs it (the team, 2026-12-13).
        V2Constants.AUTO_VOLLEY_BOOST = false;
        try {
            for (Alliance a : Alliance.values()) {
                Run r = run(a, "physics", true);
                System.out.print("PHYSICS" + r.report);
                assertTrue(r.match.physics());
                assertEquals(0, r.whiteFlashes, a + " physics: no white shooting flashes");
                assertTwoTipsAssured(r, a + " physics");
                assertTrue(r.unintendedContacts().isEmpty(), a + " physics contact: " + r.unintendedContacts());
            }
        } finally {
            ShotModel.GRIP_EFFICIENCY = savedGrip;
            V2Constants.AUTO_VOLLEY_BOOST = savedBoost;
        }
    }

    @Test
    void aShooterEncoderFaultTurnsTheAutoLightRed() throws IOException {
        Run r = run(Alliance.RED, "shooter-light-fault", false, (sim, seconds) -> {
            // SET BY HAND: fail after the first volley so this checks an ACTIVE-loop change.
            if (seconds >= 3.0) sim.shooter.setMeasuredShaftSpeedFraction(0.0);
        });
        RunResult log = RunResult.fromRlog("Auto shooter light fault", r.rlog, ACTIVE_TICKS);
        assertEquals(0.277, log.finalValue("RealOutputs/Lights/position"), 1e-9,
                "SPEC (goBILDA chart): the light chain must show red on a shooter encoder fault");
    }

    @Test
    void aPinpointFaultTurnsTheAutoLightRed() throws IOException {
        Run r = run(Alliance.RED, "pinpoint-light-fault", false, (sim, seconds) -> {
            // SET BY HAND: inject the fault in ACTIVE, after the first volley.
            if (seconds >= 3.0) sim.pinpoint.forceFault(
                    com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED);
        });
        RunResult log = RunResult.fromRlog("Auto Pinpoint light fault", r.rlog, ACTIVE_TICKS);
        assertEquals(0.277, log.finalValue("RealOutputs/Lights/position"), 1e-9,
                "SPEC (goBILDA chart): the light chain must show red on a Pinpoint fault");
    }

    /** Inside RED's loading zone (field file loadingZoneRed). */
    static boolean inLoadingZone(double x, double y) {
        return x > V2AutoPoses.LOADING_ZONE_MIN_X && x < V2AutoPoses.LOADING_ZONE_MAX_X
                && y > V2AutoPoses.LOADING_ZONE_MIN_Y && y < V2AutoPoses.LOADING_ZONE_MAX_Y;
    }

    Run run(Alliance alliance, String suffix) throws IOException {
        return run(alliance, suffix, false);
    }

    /** One run; physics: launches fly as real balls into the physics hive (BiobuzzMatch.usePhysics). */
    static Run run(Alliance alliance, String suffix, boolean physics) throws IOException {
        return run(alliance, suffix, physics, (sim, seconds) -> { });
    }

    private static Run run(Alliance alliance, String suffix, boolean physics,
                           BiConsumer<BioHorsV2Sim, Double> perturb) throws IOException {
        File root = StateMachineAutoMatchTest.projectRoot();
        File assets = new File(root, "TeamCode/src/main/assets/autos");
        BioHorsV2Sim sim = new BioHorsV2Sim();
        boolean red = alliance == Alliance.RED;
        List<com.pedropathing.math.Pose> pickups = new ArrayList<>();
        pickups.add(AutoPoses.of(alliance, V2AutoPoses.FLOWER_PICKUP));
        pickups.add(AutoPoses.of(alliance, V2AutoPoses.WEST_FLOWER_PICKUP));
        BiobuzzMatch match = new BiobuzzMatch(sim, StateMachineAutoMatchTest.readJson(new File(assets, "biobuzz.field.json")),
                StateMachineAutoMatchTest.readJson(new File(assets, "robot-v2.json")), red, TwoTipV2Auto.PRELOAD)
                .flowerBarReach(FRAME_FRONT_IN, BAR_TIP_IN)
                .scoringSpot(pose -> V2ShootingZone.inAnyZone(alliance, pose))
                .flowerPickups(pickups);
        if (physics) match.usePhysics();
        if (forcedMisses != null) match.missLaunches(forcedMisses[0], forcedMisses[1]);
        com.pedropathing.math.Pose start = AutoPoses.of(alliance, V2AutoPoses.START);
        sim.placeAt(start.x(), start.y(), start.heading());

        String tag = "v2-auto-" + alliance.name().toLowerCase(Locale.ROOT) + (suffix.isEmpty() ? "" : "-" + suffix);
        Path rlog = new File(root, "TeamCode/build/sim/" + tag + ".rlog").toPath();
        Files.createDirectories(rlog.getParent());
        Path trace = new File(root, "TeamCode/build/sim/" + tag + ".trace.csv").toPath();

        Run r = new Run();
        double[] lastGate = {0.0};
        r.match = match;
        r.rlog = rlog;
        double[] time = {0};
        double[] last = {start.x(), start.y()};
        boolean[] wasWhite = {false};
        try (PrintWriter out = new PrintWriter(Files.newBufferedWriter(trace, StandardCharsets.UTF_8))) {
            out.println("t,x,y,h,turretDeg,barPos,gateOpen,shooterRpm,held,scored,tips,upNorth,state,pollen");
            OpMode.blackboard.clear();
            OpMode.blackboard.put("biohors.alliance", alliance.name());
            if (!Double.isNaN(lastFlowerTimeNeededS)) OpMode.blackboard.put(ConfiguredV2Auto.LAST_FLOWER_TIME_NEEDED, lastFlowerTimeNeededS);
            OpMode.blackboard.put(ConfiguredV2Auto.VOLLEY_BOOST, V2Constants.AUTO_VOLLEY_BOOST);
            OpModeRunner.forTeamClass(ConfiguredV2Auto.class, sim.hardwareMap)
                    .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                    .keepBlackboard(true)
                    .tickSeconds(TICK_S)
                    .initLoopTicks(INIT_TICKS)
                    .activeTicks(ACTIVE_TICKS)
                    .eachTick(dt -> {
                        perturb.accept(sim, time[0]);
                        sim.step(dt);
                        match.step(dt);
                        // SPEC (goBILDA chart): white is PWM position 1.0. Observe the actual
                        // single output, independently of the auto's state or flash requests.
                        boolean white = sim.light.getPosition() == 1.0;
                        if (white && !wasWhite[0]) r.whiteFlashes++;
                        wasWhite[0] = white;
                        Logger.recordOutput("Lights/position", sim.light.getPosition());
                        Logger.recordOutput("Lights/whiteFlashes", r.whiteFlashes);
                        time[0] += dt;
                        Object s = OpMode.blackboard.get(TwoTipV2Auto.STATE_KEY);
                        if (s != null) Logger.recordOutput("Auto/State", (String) s);
                        Logger.recordOutput("Turret/deg", sim.turretDeg());
                        double stepIn = Math.hypot(sim.drivePlant.getX() - last[0], sim.drivePlant.getY() - last[1]);
                        last[0] = sim.drivePlant.getX();
                        last[1] = sim.drivePlant.getY();
                        boolean green = sim.light.getPosition() == V2Constants.LIGHT_GREEN;
                        if (green) r.greenTicks++;
                        if (green && (s == null || !((String) s).startsWith("SHOOT_")) && r.greenOutsideShooting++ < 8) {
                            r.greenOutsideLog.append(String.format(Locale.ROOT, " %s@%.2fs", s, time[0]));
                        }
                        // Not while it closes along its motion profile: the volley is over by then.
                        boolean closing = sim.gate.getPosition() < lastGate[0];
                        lastGate[0] = sim.gate.getPosition();
                        if (sim.gateCommandedOpen() && !closing && !green) r.firingNotGreen++;
                        if ("SWEEP_GARDEN".equals(s) || "TURN_OUT".equals(s)) {
                            double wx = alliance == Alliance.RED ? sim.drivePlant.getX() : -sim.drivePlant.getX();
                            r.minSweepX = Double.isNaN(r.minSweepX) ? wx : Math.min(r.minSweepX, wx);
                        }
                        r.maxTurretDeg = Math.max(r.maxTurretDeg, Math.abs(sim.turretDeg()));
                        if (sim.gateCommandedOpen()) r.maxVolleyTurretDeg = Math.max(r.maxVolleyTurretDeg, Math.abs(sim.turretDeg()));
                        if (s != null && (r.states.isEmpty() || !r.states.get(r.states.size() - 1).equals(s))) {
                            r.states.add((String) s);
                            r.stateStarts.add(time[0]);
                            r.stateStartSpeeds.add(stepIn / dt);
                        } else if ("DONE".equals(s)) {
                            r.movedAfterParkIn += stepIn;
                        }
                        StringBuilder pollen = new StringBuilder();
                        for (double[] p : match.pollenNow()) {
                            if (pollen.length() > 0) pollen.append(' ');
                            pollen.append(String.format(Locale.ROOT, "%.1f:%.1f:%.1f", p[0], p[1], p[2]));
                        }
                        out.printf(Locale.ROOT, "%.2f,%.3f,%.3f,%.4f,%.2f,%.3f,%d,%.0f,%d,%d,%d,%d,%s,%s%n",
                                time[0], sim.drivePlant.getX(), sim.drivePlant.getY(), sim.drivePlant.getHeading(),
                                sim.turretDeg(), sim.flowerLeftPlant.getPosition(), sim.gateReallyOpen() ? 1 : 0,
                                sim.shooterRpm(), match.held(), match.scored(), match.tips(),
                                match.upCellNorth() ? 1 : 0, s == null ? "" : s, pollen);
                    })
                    .runLogged(BioHorsSim.ROBOT_CONFIG, rlog);
        }
        RunResult logged = RunResult.fromRlog(tag, rlog, ACTIVE_TICKS);
        r.whiteFlashes = (int) logged.finalValue("RealOutputs/Lights/whiteFlashes");
        r.end = new double[] {sim.drivePlant.getX(), sim.drivePlant.getY(), sim.drivePlant.getHeading()};

        StringBuilder rep = new StringBuilder(String.format(Locale.ROOT, "%n== V2 two-tip %s%n", alliance));
        for (int i = 0; i < r.states.size(); i++) {
            rep.append(String.format(Locale.ROOT, "  %-18s %6.2f s%n", r.states.get(i), r.stateStarts.get(i)));
        }
        rep.append(String.format(Locale.ROOT,
                "  scored %d (missed %d, launched %d, collected %d), tips %d at %s, held at end %d%n",
                match.scored(), match.missed(), match.launched(), match.collected(), match.tips(), match.tipTimes(),
                match.held()));
        rep.append(String.format(Locale.ROOT, "  turret at most %.1f deg in a volley, %.1f deg over the whole auto; garden sweep reached x %.1f%n",
                r.maxVolleyTurretDeg, r.maxTurretDeg, r.minSweepX));
        rep.append(String.format(Locale.ROOT, "  strafe %.0f %% of %.0f in driven; ended at (%.1f, %.1f, %.0f deg)%n",
                100 * match.strafeFraction(), match.drivenIn(), r.end[0], r.end[1], Math.toDegrees(r.end[2])));
        rep.append("  contacts: ").append(match.contacts()).append('\n');
        rep.append("  misses: ").append(match.missLog()).append('\n');
        r.report = rep.toString();
        return r;
    }
}
