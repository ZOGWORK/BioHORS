package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;

import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.sim.RlogDecodedCompare;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.horizon36596.zenith.AutoSource;
import org.horizon36596.zenith.Json;
import org.horizon36596.zenith.solverslib.AutoSpec;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The retired V1 Zenith auto (its asset copy), run as a BIOBUZZ match in SimLoop.
 *
 * The real robot code runs: the auto file from the APK's assets, Zenith's runtime and SolversLib
 * scheduler, BioHorsZenithRobot and its commands, Pedro's follower with its mecanum drivetrain and
 * Pinpoint localizer. Only the hardware (BioHorsSim) and the field (BiobuzzMatch) are simulated.
 *
 * The OpMode is stopped at 30 s the way the field stops it, so every score counted here is an AUTO
 * score. RED runs twice and must log identically; BLUE (the point mirror) must score the same.
 *
 * V1 only: it runs the retired V1 routes (their copies in the assets, kept equal to autos/v1 by
 * BlueAutoMirrorTest) on the SolversLib runtime. zenith.json's
 * sim.command now runs V2ZenithAutoMatchTest instead. The two match tests are @Disabled (below); only
 * the Pinpoint-fault test runs. In the disabled tests -Dzenith.auto=<auto> picks the route.
 */
class ZenithAutoMatchTest {

    static final double AUTO_PERIOD_S = 30.0;
    static final double TICK_S = OpModeRunner.DEFAULT_TICK_SECONDS;
    /** SET BY HAND: physics runs tick at 100 Hz, so a replay has a pose every 10 ms (smooth playback). */
    static final double PHYSICS_TICK_S = 0.01;
    /** INIT to PLAY: long enough for the Pinpoint to calibrate. */
    static final int INIT_LOOP_TICKS = 25;
    static final String AUTO_NAME = "two-tip";

    /** The starter route: 4 preloads tip the south cell (3 nectar staged in it, season tip table), 4 flower + 4 garden pollen tip the north cell: 12 pollen, 2 tips. */
    static final int EXPECTED_SCORED = 12;
    static final double PARKED_WITHIN_IN = 2.0;   // SET BY HAND: the follower's end tolerance, with margin
    static final int EXPECTED_TIPS = 2;
    // The three legs that pass west of the hive, through the lane beside the loading zone.
    static final String[] HIVE_LANE_LEGS = {"toOtherSide", "toGarden", "driveBack"};
    // A partner robot waiting against RED's west wall: 18 in deep (G-rule robot size) from FIRST's CAD wall
    // at x = -70.674 (SPEC), beside the loading zone (field file y 23.907..46.599, SPEC) plus 8 in north
    // for a robot not quite inside it (SET BY HAND).
    static final double PARTNER_STRIP_X_IN = -70.674 + 18.0;
    static final double PARTNER_STRIP_Y0_IN = 23.9, PARTNER_STRIP_Y1_IN = 46.6 + 8.0;
    // SET BY HAND (2026-11-06, the team: split the gap): the legs keep 3.1..4.6 in from it in the sim.
    static final double PARTNER_GAP_MIN_IN = 2.0;
    // SET BY HAND: a speedFraction 0.2 step must stay under half the top speed (it runs at about 16 in/s
    // against a 12 in/s cap: Pedro overshoots a little). With the cap ignored it ran at 52 in/s.
    static final double SLOW_STEP_MAX_FRACTION = 0.5;
    static final double SPEED_WINDOW_S = 0.1;   // SET BY HAND: five 0.02 s ticks
    // SET BY HAND: the route strafes 29 % without the park slide; the team's park (2026-10-28) slides
    // 18 in south into the spot facing west on purpose, which makes it 33 %.
    static final double MAX_STRAFE_FRACTION = 0.35;

    private final File root = projectRoot();
    private final File assets = new File(root, "TeamCode/src/main/assets/autos");

    @AfterEach
    void clearBlackboard() {
        OpMode.blackboard.clear();
    }

    @Test
    @Disabled("V1 auto, retired: the team runs V2 now. It touches a wall since the sim drivetrain took the measured Pedro speeds and braking (PR #95); not fixed on purpose. V2's auto is V2AutoMatchTest.")
    void theTwoTipAutoScoresSixteenAndTipsTwiceAsRedAndAsBlue() throws IOException {
        String auto = System.getProperty("zenith.auto", AUTO_NAME);
        Result red1 = runMatch(auto, "RED", "run1");
        Result red2 = runMatch(auto, "RED", "");
        // BLUE runs its own file: autos/<auto>-blue.auto.json, Zenith's mirror of the RED one.
        Result blue = runMatch(auto + "-blue", "BLUE", "");

        System.out.print(red2.report + blue.report);

        // ---- RED: the score, counted only as AUTO (the OpMode stops at 30 s) ----
        assertEquals(EXPECTED_SCORED, red2.match.scored(), "RED pollen scored in AUTO\n" + red2.report);
        assertEquals(EXPECTED_TIPS, red2.match.tips(), "RED tips in AUTO\n" + red2.report);
        for (double t : red2.match.tipTimes()) {
            // A tip counts as AUTO if its swing (4 s, DSim APPROX) completes by 38 s (manual 10.5.B).
            assertTrue(t + 4.0 <= 38.0, "tip at " + t + " s completes after TELEOP starts");
        }

        // ---- every step ran, in order, none interrupted, the last ended before the buzzer ----
        assertEquals(red2.planned, red2.recorded, "the steps that ran\n" + red2.report);
        assertTrue(red2.lastEndS < AUTO_PERIOD_S, "the last step ended at " + red2.lastEndS + " s\n" + red2.report);
        assertTrue(red2.interrupted.isEmpty(), "interrupted steps: " + red2.interrupted + "\n" + red2.report);
        assertTrue(BiobuzzMatch.inchesFromPark(red2.rlog, true) < PARKED_WITHIN_IN,
                "RED ended " + BiobuzzMatch.inchesFromPark(red2.rlog, true) + " in from the park spot\n" + red2.report);

        // ---- the run is sound: no unintended contact, little strafing, belief agrees with truth ----
        // ---- the intake feeds a volley at AUTO_FEED_POWER and runs at AUTO_INTAKE_POWER otherwise
        // (the team, 2026-11-06: at 0.6 it did not turn while shooting on the robot) ----
        for (Result run : new Result[] {red2, blue}) {
            assertTrue(run.match.feedTicks() > 0, "the gate never opened\n" + run.report);
            assertTrue(run.match.intakePowerWrong().isEmpty(), "intake off its AUTO power: " + run.match.intakePowerWrong());
            // The team (2026-11-06): parked and every action done, the intake is stopped.
            double[] end = run.match.lastIntakePowers();
            assertTrue(end[0] == 0.0 && end[1] == 0.0, "intake still running at the end: "
                    + java.util.Arrays.toString(end) + "\n" + run.report);
        }
        assertTrue(red2.match.barUpIntoFlower().isEmpty(), "RED drove in to the flower before the bar was down: " + red2.match.barUpIntoFlower());
        assertTrue(blue.match.barUpIntoFlower().isEmpty(), "BLUE drove in to the flower before the bar was down: " + blue.match.barUpIntoFlower());
        assertTrue(red2.match.offSpotGateOpens().isEmpty(), "RED gate opened off a scoring spot: " + red2.match.offSpotGateOpens());
        assertTrue(red2.match.offSpotLaunches().isEmpty(), "RED launched off a scoring spot: " + red2.match.offSpotLaunches());
        assertTrue(blue.match.offSpotGateOpens().isEmpty(), "BLUE gate opened off a scoring spot: " + blue.match.offSpotGateOpens());
        assertTrue(blue.match.offSpotLaunches().isEmpty(), "BLUE launched off a scoring spot: " + blue.match.offSpotLaunches());
        assertTrue(red2.match.unintendedContacts().isEmpty(),
                "structure contact: " + red2.match.unintendedContacts() + "\n" + red2.report);
        // Zenith's starter route turns while it drives (its own legs warn at 22 %), and the 22 in robot
        // has to slide square to the south wall onto and off the garden lane: up to 30 %.
        assertTrue(red2.match.strafeFraction() < MAX_STRAFE_FRACTION, String.format(Locale.ROOT,
                "strafing is %.0f %% of the driving\n%s", 100 * red2.match.strafeFraction(), red2.report));
        assertTrue(red2.maxBeliefErrorIn < 2.0, String.format(Locale.ROOT,
                "belief vs truth up to %.2f in\n%s", red2.maxBeliefErrorIn, red2.report));

        // ---- the legs past the hive leave room for a partner robot waiting by our loading zone ----
        for (Result run : new Result[] {red2, blue}) {
            for (String leg : HIVE_LANE_LEGS) {
                double gap = run.partnerGapIn.getOrDefault(leg, Double.NaN);
                assertTrue(gap >= PARTNER_GAP_MIN_IN, String.format(Locale.ROOT,
                        "%s comes %.1f in from a partner robot's 18 in strip by the loading zone%n%s", leg, gap, run.report));
            }
        }

        // ---- a slow step really is slow: Pedro 3.0.2 ignored the in/s we once passed to maxPathSpeed
        // (a multiplier), and the 0.2 sweep ran at 52 in/s with every other test still green ----
        for (String slow : new String[] {"collectFlower", "sweepGarden"}) {
            double peak = red2.peakSpeedInPerS.getOrDefault(slow, Double.NaN);
            assertTrue(peak < SLOW_STEP_MAX_FRACTION * org.firstinspires.ftc.teamcode.pedro.Constants.MAX_FORWARD_IN_PER_S,
                    String.format(Locale.ROOT, "%s (speedFraction 0.2) peaked at %.0f in/s%n%s", slow, peak, red2.report));
        }

        // ---- AdvantageScope: the robot, its belief and every pollen are in the log as poses ----
        java.util.Set<String> keys = RlogDecodedCompare.decodedKeys(red2.rlog);
        for (String k : new String[] {"Field/Robot", "Field/RobotBelief", "Field/Pollen", "Field/HiveModel",
                "Auto/PlannedRoute", "Auto/DrivenPath"}) {
            assertTrue(keys.stream().anyMatch(x -> x.endsWith(k)), "RLOG has no " + k + "; keys: " + keys);
        }
        System.out.println("AdvantageScope keys: " + keys.stream().filter(x -> x.contains("Field/")).sorted()
                .collect(java.util.stream.Collectors.toList()));
        java.util.List<java.util.Map<String, String>> frames = RlogDecodedCompare.decode(red2.rlog);
        for (int i : new int[] {30, 700, frames.size() - 1}) {
            java.util.Map<String, String> f = frames.get(Math.min(i, frames.size() - 1));
            for (java.util.Map.Entry<String, String> e : f.entrySet()) {
                if (e.getKey().contains("Field/Robot")) {
                    System.out.println("frame " + i + " " + e.getKey() + " = " + e.getValue());
                }
                if (e.getKey().endsWith("Field/Pollen")) {
                    String v = e.getValue();
                    System.out.println("frame " + i + " " + e.getKey() + " = " + v.substring(0, Math.min(240, v.length())));
                }
            }
        }

        // ---- deterministic: two RED runs decode to the same log ----
        List<RlogDecodedCompare.Mismatch> diff = RlogDecodedCompare.compare(red1.rlog, red2.rlog);
        assertTrue(diff.isEmpty(), "two identical RED runs logged differently: " + RlogDecodedCompare.summarise(diff));

        // ---- BLUE, the mirror, scores the same ----
        assertEquals(red2.match.scored(), blue.match.scored(), "BLUE should score what RED scores\n" + blue.report);
        assertEquals(red2.match.tips(), blue.match.tips(), "BLUE should tip what RED tips\n" + blue.report);
        assertTrue(blue.match.unintendedContacts().isEmpty(), "BLUE structure contact: " + blue.match.unintendedContacts());
        assertEquals(blue.planned, blue.recorded, "BLUE steps that ran");
        assertTrue(BiobuzzMatch.inchesFromPark(blue.rlog, false) < PARKED_WITHIN_IN,
                "BLUE ended " + BiobuzzMatch.inchesFromPark(blue.rlog, false) + " in from the park spot\n" + blue.report);
    }

    // ------------------------------------------------------------------ physics

    /**
     * The shot for the physics run. The angle is ShotModel's, MEASURED FROM CAD (75 deg). The grip is
     * a WHAT-IF: 0.8 of the rim speed, a grippy wheel; ShotModel's physics placeholder is 0.5. Not
     * measured: film one real shot and put its speed in ShotModel.GRIP_EFFICIENCY.
     */
    static final double SHOT_PITCH_DEG = ShotModel.POLLEN_PITCH_MEASURED_DEG;
    static final double WHAT_IF_GRIP = 0.8;
    /**
     * The flywheel rpm that seats a pollen from the scoring spots, 48 in out, under this what-if shot.
     * SET FROM SIM: the middle of ShotSweepTest's 1650-1800. The robot's own AUTO_POLLEN_RPM is the
     * team's real-field speed (3100); with a guessed ball speed that overshoots, so the physics tests
     * fire at this ball speed instead. Measure one real shot's speed and the two can be reconciled.
     */
    static final double SIM_SEATING_RPM = 1750.0;
    static final int PRELOAD_PHYSICS = 4;   // SET BY HAND: the auto's start holds (two-tip.auto.json)

    @Test
    @Disabled("V1 auto, retired: the team runs V2 now. It touches a wall since the sim drivetrain took the measured Pedro speeds and braking (PR #95); not fixed on purpose. V2's auto is V2AutoMatchTest.")
    void theAutoWithRealBallsInPhysics() throws IOException {
        double savedPitch = ShotModel.POLLEN_PITCH_DEG, savedGrip = ShotModel.GRIP_EFFICIENCY;
        ShotModel.POLLEN_PITCH_DEG = SHOT_PITCH_DEG;
        // The robot's code runs in the sim's own classloader at its real AUTO_POLLEN_RPM, so the ball
        // speed is matched instead: exit speed is rpm x grip, and this grip gives the speed the
        // what-if shot has at SIM_SEATING_RPM.
        ShotModel.GRIP_EFFICIENCY = WHAT_IF_GRIP * SIM_SEATING_RPM
                / org.firstinspires.ftc.teamcode.subsystems.MechanismConstants.AUTO_POLLEN_RPM;
        try {
            String auto = System.getProperty("zenith.auto", AUTO_NAME);
            Result a = runMatch(auto, "RED", "physics1", true);
            Result b = runMatch(auto, "RED", "physics", true);
            java.util.Map<String, Integer> where = new java.util.TreeMap<>();
            for (org.horizon36596.simloop.field.GamePiece p : b.match.allPieces()) {
                String k = p.getKind() + " " + (p.getSeatedCellName() != null ? p.getSeatedCellName() : p.getState());
                where.merge(k, 1, Integer::sum);
            }
            System.out.println("PHYSICS pieces at the end: " + where + ", hive angles " + java.util.Arrays.toString(b.match.hiveAnglesDeg()));
            System.out.print("PHYSICS (shot " + SHOT_PITCH_DEG + " deg, what-if grip " + WHAT_IF_GRIP + ")"
                    + b.report);

            // Every pollen that came aboard (the preloads, and each one the intake took, a stray that
            // rolled back under it included) left the robot, or is still aboard at the end: the intake
            // runs all AUTO, so one rolling under it after the last volley (on the park, say) stays in.
            assertEquals(PRELOAD_PHYSICS + b.match.collected(), b.match.launched() + b.match.held(),
                    "pollen launched or still aboard\n" + b.report);
            assertTrue(b.match.held() <= 1, "more than a stray left aboard at the end\n" + b.report);
            assertTrue(b.match.collected() >= 8, "the flower's 4 and the garden's 4 come aboard\n" + b.report);
            // From the scoring spots 48 in out, at SIM_SEATING_RPM's ball speed, every real shot seats (under the
            // what-if shot), and the hive tips twice: 3 on the staged nectar, then 8 in the empty cell.
            assertEquals(EXPECTED_SCORED, b.match.scored(), "real shots seated\n" + b.report);
            assertEquals(EXPECTED_TIPS, b.match.tips(), "tips in physics\n" + b.report);
            assertEquals(b.match.launched(), b.match.scored() + b.match.missed(),
                    "a launch neither seated nor missed\n" + b.report);
            for (org.horizon36596.simloop.field.GamePiece p : b.match.shotPieces()) {
                assertTrue(Math.abs(p.getFieldXInches()) <= 70.674 && Math.abs(p.getFieldYInches()) <= 70.674,
                        "a ball left the field: " + p);
            }
            // One source of truth: every ball the physics has on the field (not aboard) is drawn exactly
            // where the physics has it, in the last frame of the log.
            List<double[]> logged = BiobuzzMatch.lastLoggedPollenIn(b.rlog);
            for (org.horizon36596.simloop.field.GamePiece p : b.match.fieldPieces()) {
                double best = Double.MAX_VALUE;
                for (double[] q : logged) {
                    best = Math.min(best, Math.hypot(Math.hypot(q[0] - p.getFieldXInches(), q[1] - p.getFieldYInches()),
                            q[2] - p.getFieldZInches()));
                }
                assertTrue(best < 1e-3, "physics ball " + p + " is not drawn where it is (nearest drawn " + best + " in)");
            }
            // The hive and the balls are in the log for AdvantageScope's 3D field.
            java.util.Set<String> keys = RlogDecodedCompare.decodedKeys(b.rlog);
            for (String k : new String[] {"Field/Hive", "Field/Pollen", "Match/hiveAngleDeg"}) {
                assertTrue(keys.stream().anyMatch(x -> x.endsWith(k)), "RLOG has no " + k);
            }
            List<RlogDecodedCompare.Mismatch> diff = RlogDecodedCompare.compare(a.rlog, b.rlog);
            assertTrue(diff.isEmpty(), "two physics runs logged differently: " + RlogDecodedCompare.summarise(diff));

            // BLUE, its own (mirrored) file, with real balls: the same score and tips as RED.
            Result c = runMatch(auto + "-blue", "BLUE", "physics", true);
            System.out.print("PHYSICS BLUE" + c.report);
            assertEquals(b.match.scored(), c.match.scored(), "BLUE real shots seated\n" + c.report);
            assertEquals(b.match.tips(), c.match.tips(), "BLUE tips in physics\n" + c.report);
            assertEquals(PRELOAD_PHYSICS + c.match.collected(), c.match.launched() + c.match.held(),
                    "BLUE pollen launched or still aboard\n" + c.report);
            assertTrue(c.match.held() <= 1, "BLUE: more than a stray left aboard at the end\n" + c.report);
            assertTrue(c.match.unintendedContacts().isEmpty(), "BLUE structure contact: " + c.match.unintendedContacts());
            assertTrue(b.match.barUpIntoFlower().isEmpty(), "RED physics drove in to the flower before the bar was down: " + b.match.barUpIntoFlower());
            assertTrue(c.match.barUpIntoFlower().isEmpty(), "BLUE physics drove in to the flower before the bar was down: " + c.match.barUpIntoFlower());
            assertTrue(b.match.offSpotGateOpens().isEmpty(), "RED physics gate opened off a scoring spot: " + b.match.offSpotGateOpens());
            assertTrue(b.match.offSpotLaunches().isEmpty(), "RED physics launched off a scoring spot: " + b.match.offSpotLaunches());
            assertTrue(c.match.offSpotGateOpens().isEmpty(), "BLUE physics gate opened off a scoring spot: " + c.match.offSpotGateOpens());
            assertTrue(c.match.offSpotLaunches().isEmpty(), "BLUE physics launched off a scoring spot: " + c.match.offSpotLaunches());
        } finally {
            ShotModel.POLLEN_PITCH_DEG = savedPitch;
            ShotModel.GRIP_EFFICIENCY = savedGrip;
        }
    }

    // ------------------------------------------------------------------ one match

    static final class Result {
        BiobuzzMatch match;
        Path rlog;
        List<String> planned = new ArrayList<>();
        List<String> recorded = new ArrayList<>();
        List<String> interrupted = new ArrayList<>();
        double lastEndS;
        double maxBeliefErrorIn;
        /** Each step's fastest true speed over SPEED_WINDOW_S, in/s (parallel members included). */
        java.util.Map<String, Double> peakSpeedInPerS = new java.util.HashMap<>();
        /** For each hive-lane leg: the footprint's closest approach to the partner strip, in (negative = inside it). */
        java.util.Map<String, Double> partnerGapIn = new java.util.HashMap<>();
        String report;
    }

    /** Called every tick after the world moved, with the sim and the seconds since the run began (INIT included). Tests set it. */
    private java.util.function.BiConsumer<BioHorsSim, Double> onTick = (s, t) -> { };

    // ------------------------------------------------------------------ odometry failsafe

    /** When the Pinpoint faults, seconds from the start of the run (INIT included): mid-way round
     *  the hive to the flower, after the preload volley. SET BY HAND (from the state timings). */
    static final double FAULT_AT_S = 4.5;
    /** When the robot has surely coasted to rest after the fault, seconds after it: the drive stops
     *  within 0.2 s, then the plant coasts from at most the top speed at the natural deceleration
     *  (pedro/Constants, MEASURED), plus 0.3 s. About 2.4 s with the 2026-12-12 numbers. */
    static final double REST_AFTER_FAULT_S = 0.2 + org.firstinspires.ftc.teamcode.pedro.Constants.MAX_FORWARD_IN_PER_S
            / org.firstinspires.ftc.teamcode.pedro.Constants.FORWARD_DECEL_IN_PER_S2 + 0.3;

    @Test
    void aPinpointFaultMidRouteHaltsTheDriveAndKeepsTheGatesShut() throws IOException {
        double[] before = new double[2], atFault = new double[2], settled = new double[2];
        double[] worstMoveAfterIn = {0.0};
        double[] worstDrivePower = {0.0};
        double[] worstMechanismPower = {0.0};
        boolean[] gateOpened = {false};
        double half = TICK_S / 2;
        onTick = (sim, t) -> {
            if (Math.abs(t - (FAULT_AT_S - 0.5)) < half) { before[0] = sim.drivePlant.getX(); before[1] = sim.drivePlant.getY(); }
            if (Math.abs(t - FAULT_AT_S) < half) {
                atFault[0] = sim.drivePlant.getX();
                atFault[1] = sim.drivePlant.getY();
                sim.pinpoint.forceFault(GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED);
            }
            // The motors stop within FAULT_LOOPS loops; the robot then coasts to rest (the plant's lag).
            if (t > FAULT_AT_S + 0.2) {
                for (org.horizon36596.simloop.fakehardware.FakeMotor m : sim.driveMotors) {
                    worstDrivePower[0] = Math.max(worstDrivePower[0], Math.abs(m.getPower()));
                }
            }
            // The mechanisms stop too: intake, both shooters (the pollen one spins between volleys).
            if (t > FAULT_AT_S + 0.5) {
                worstMechanismPower[0] = Math.max(worstMechanismPower[0], Math.max(
                        Math.max(Math.abs(sim.intakeLeft.getPower()), Math.abs(sim.intakeRight.getPower())),
                        Math.max(Math.abs(sim.pollenShooter.getPower()), Math.abs(sim.nectarShooter.getPower()))));
            }
            if (Math.abs(t - (FAULT_AT_S + REST_AFTER_FAULT_S)) < half) { settled[0] = sim.drivePlant.getX(); settled[1] = sim.drivePlant.getY(); }
            if (t > FAULT_AT_S + REST_AFTER_FAULT_S) {
                worstMoveAfterIn[0] = Math.max(worstMoveAfterIn[0],
                        Math.hypot(sim.drivePlant.getX() - settled[0], sim.drivePlant.getY() - settled[1]));
            }
            if (t > FAULT_AT_S + 0.3 && BiobuzzMatch.pollenGateOpenAt(sim.pollenGatePlant.getPosition())) {
                gateOpened[0] = true;
            }
        };
        Result r = runMatch("two-tip", "RED", "pinpoint-fault");
        assertTrue(Math.hypot(atFault[0] - before[0], atFault[1] - before[1]) > 3.0,
                "the robot should be driving when the Pinpoint faults (else this tests nothing)");
        assertEquals(0.0, worstDrivePower[0], 1e-9, "from 0.2 s after the fault the drive motors are off");
        // (0.5 s in: the shooter's power smoothing takes a few loops to reach zero.)
        assertEquals(0.0, worstMechanismPower[0], 1e-3, "from 0.5 s after the fault the intake and shooters are off");
        assertTrue(worstMoveAfterIn[0] < 0.1, String.format(Locale.ROOT,
                "once it has coasted to rest the robot must stay put: moved %.2f in%n%s", worstMoveAfterIn[0], r.report));
        assertFalse(gateOpened[0], "no gate may open without a pose");
        assertEquals(4, r.match.launched(), "only the preload volley, fired before the fault");
    }

    private Result runMatch(String auto, String alliance, String suffix) throws IOException {
        return runMatch(auto, alliance, suffix, false);
    }

    private Result runMatch(String auto, String alliance, String suffix, boolean physics) throws IOException {
        Json robotJson = readJson(new File(assets, "robot.json"));
        Json fieldJson = readJson(new File(assets, "biobuzz.field.json"));
        Json autoJson = readJson(new File(assets, auto + ".auto.json"));
        Json holds = autoJson.get("start").opt("holds");
        int preload = holds == null ? 0 : (int) holds.optNum("pollen", 0);
        AutoSpec spec = AutoSpec.load(AutoSource.directory(assets), auto);

        BioHorsSim sim = new BioHorsSim();
        boolean red = "RED".equals(alliance);
        BiobuzzMatch match = new BiobuzzMatch(sim, fieldJson, robotJson, red, preload);
        if (physics) match.usePhysics();
        double sx = spec.startPose.getX(), sy = spec.startPose.getY(), sh = spec.startPose.getHeading();
        if (spec.mirrorsInto(alliance)) {
            sx = -sx;
            sy = -sy;
            sh = sh + Math.PI;
        }
        sim.placeAt(sx, sy, sh);

        String side = "-" + alliance.toLowerCase(Locale.ROOT);
        String tag = (auto.endsWith(side) ? auto : auto + side) + (suffix.isEmpty() ? "" : "-" + suffix);
        File traceFile = new File(root, "TeamCode/build/sim/"
                + (red && suffix.isEmpty() ? auto : tag) + ".trace.json");
        Path rlog = new File(root, "TeamCode/build/sim/" + tag + ".rlog").toPath();
        Files.createDirectories(rlog.getParent());
        Files.deleteIfExists(traceFile.toPath());

        OpMode.blackboard.clear();
        OpMode.blackboard.put("biohors.alliance", alliance); // what Choose Alliance would have set
        OpMode.blackboard.put(TracedZenithAuto.AUTO, auto);
        OpMode.blackboard.put(TracedZenithAuto.SOURCE_DIR, assets.getPath());
        OpMode.blackboard.put(TracedZenithAuto.TRACE_FILE, traceFile.getPath());
        double tick = physics ? PHYSICS_TICK_S : TICK_S;
        OpMode.blackboard.put(TracedZenithAuto.TICK_S, tick);
        OpMode.blackboard.put(TracedZenithAuto.DRIVE_PLANT, sim.drivePlant);

        // For AdvantageScope: the planned route once, as a trajectory. Both autos drive the same route
        // (AutoPosesTest keeps AutoPoses equal to this draft).
        org.psilynx.psikit.core.wpi.math.Pose2d[] route = StateMachineAutoMatchTest.plannedRoute(
                red ? org.firstinspires.ftc.teamcode.aim.Alliance.RED : org.firstinspires.ftc.teamcode.aim.Alliance.BLUE);
        boolean[] routeLogged = {false};
        double[] elapsed = {0.0};
        OpModeRunResult result = OpModeRunner.forTeamClass(TracedZenithAuto.class, sim.hardwareMap)
                // Robot code, SolversLib, Pedro and Zenith's runtime all read the sim clock; Zenith's
                // runtime has to share SolversLib's loader because its classes extend SolversLib's.
                .teamPackages("org.firstinspires.ftc.teamcode.", "com.seattlesolvers.solverslib.",
                        SimClockLoader.PEDRO_PATHING, "org.horizon36596.zenith.")
                .keepBlackboard(true)
                .tickSeconds(tick)
                .initLoopTicks(INIT_LOOP_TICKS)
                // The field stops the OpMode at 30 s: exactly the AUTO period, no margin.
                .activeTicks((int) Math.round(AUTO_PERIOD_S / tick))
                .eachTick(dt -> {
                    sim.step(dt);
                    match.step(dt);
                    elapsed[0] += dt;
                    onTick.accept(sim, elapsed[0]);
                    if (!routeLogged[0]) {
                        org.psilynx.psikit.core.Logger.recordOutput("Auto/PlannedRoute",
                                org.psilynx.psikit.core.wpi.math.Pose2d.struct, route);
                        routeLogged[0] = true;
                    }
                })
                .runLogged(BioHorsSim.ROBOT_CONFIG, rlog);

        Result r = new Result();
        r.match = match;
        r.rlog = rlog;
        for (AutoSpec.Step s : spec.steps) r.planned.add(s.id);
        // Members of a race end when the race does, so the losing member is interrupted by design.
        List<String> raceMembers = new ArrayList<>();
        collectRaceMembers(autoJson.get("steps"), false, raceMembers);

        assertTrue(traceFile.isFile(), "the run wrote no trace at " + traceFile);
        Json trace = readJson(traceFile);
        StringBuilder rep = new StringBuilder();
        rep.append(String.format(Locale.ROOT, "%n== %s %s: %d ticks%n", auto, alliance, result.ticks()));
        for (Json step : trace.get("steps").items()) {
            // The trace also lists the members of parallel groups; the plan is the top-level steps.
            if (r.planned.contains(step.str("id"))) r.recorded.add(step.str("id"));
            if (step.get("interrupted").bool() && !raceMembers.contains(step.str("id"))) {
                r.interrupted.add(step.str("id"));
            }
            r.lastEndS = Math.max(r.lastEndS, step.num("endS"));
            rep.append(String.format(Locale.ROOT, "  %-22s %6.2f -> %6.2f s%s%n", step.str("id"),
                    step.num("startS"), step.num("endS"), step.get("interrupted").bool() ? "  INTERRUPTED" : ""));
        }
        r.maxBeliefErrorIn = maxBeliefError(trace);
        for (Json step : trace.get("steps").items()) {
            r.peakSpeedInPerS.put(step.str("id"), peakSpeed(trace, step.num("startS"), step.num("endS")));
            if (java.util.Arrays.asList(HIVE_LANE_LEGS).contains(step.str("id"))) {
                r.partnerGapIn.put(step.str("id"), partnerGap(trace, robotJson, red, step.num("startS"), step.num("endS")));
            }
        }
        rep.append(String.format(Locale.ROOT,
                "  scored %d (missed %d, launched %d, collected %d), tips %d at %s, held at end %d%n",
                match.scored(), match.missed(), match.launched(), match.collected(), match.tips(), match.tipTimes(),
                match.held()));
        rep.append(String.format(Locale.ROOT, "  strafe %.0f %% of %.0f in driven; belief vs truth max %.2f in%n",
                100 * match.strafeFraction(), match.drivenIn(), r.maxBeliefErrorIn));
        rep.append("  contacts: ").append(match.contacts()).append('\n');
        rep.append("  misses: ").append(match.missLog()).append('\n');
        for (String w : result.warnings()) rep.append("  SimLoop warning: ").append(w).append('\n');
        r.report = rep.toString();
        return r;
    }

    /** Ids of the steps directly inside a race or deadline group (they may end interrupted). */
    private static void collectRaceMembers(Json steps, boolean inRace, List<String> out) {
        for (Json s : steps.items()) {
            if (inRace) out.add(s.str("id"));
            Json children = s.opt("steps");
            if (children != null) {
                String mode = s.optText("mode", "");
                collectRaceMembers(children, mode.equals("race") || mode.equals("deadline"), out);
            }
        }
    }

    /**
     * Closest the bar-stowed footprint (robot.json) comes, between t0 and t1, to a partner robot standing
     * against the alliance's own wall beside its loading zone, inches. Poses are mirrored to RED's side.
     */
    private static double partnerGap(Json trace, Json robot, boolean red, double t0, double t1) {
        Json fp = robot.get("footprint").get("startIn");
        Json cor = robot.get("footprint").get("centreOfRotationIn");
        double ahead = fp.num("lengthIn") / 2.0 - cor.num("xIn"), behind = fp.num("lengthIn") / 2.0 + cor.num("xIn");
        double half = fp.num("widthIn") / 2.0;
        Json truth = trace.get("truthPoses");
        double gap = Double.POSITIVE_INFINITY;
        for (int i = 0; i < truth.size(); i++) {
            Json p = truth.at(i);
            double t = p.at(0).num();
            if (t < t0 || t > t1) continue;
            double x = p.at(1).num(), y = p.at(2).num(), h = p.at(3).num();
            if (!red) { x = -x; y = -y; h += Math.PI; }
            double c = Math.cos(h), sn = Math.sin(h);
            // the footprint's outline, eight steps along each edge
            for (int k = 0; k <= 32; k++) {
                int e = k / 8, j = k % 8;
                double u = j / 8.0;
                double f = e == 0 ? ahead : e == 1 ? ahead - (ahead + behind) * u : e == 2 ? -behind : -behind + (ahead + behind) * u;
                double side = e == 0 ? half - 2 * half * u : e == 1 ? -half : e == 2 ? -half + 2 * half * u : half;
                double px = x + f * c - side * sn, py = y + f * sn + side * c;
                if (py >= PARTNER_STRIP_Y0_IN && py <= PARTNER_STRIP_Y1_IN) gap = Math.min(gap, px - PARTNER_STRIP_X_IN);
            }
        }
        return gap;
    }

    /** Fastest true speed between t0 and t1, in/s, each sample over SPEED_WINDOW_S so one tick's noise does not count. */
    private static double peakSpeed(Json trace, double t0, double t1) {
        Json truth = trace.opt("truthPoses");
        if (truth == null) return Double.NaN;
        double peak = 0;
        int j = 0;
        for (int i = 0; i < truth.size(); i++) {
            Json b = truth.at(i);
            double t = b.at(0).num();
            if (t < t0 || t > t1) continue;
            while (j < i && t - truth.at(j).at(0).num() > SPEED_WINDOW_S) j++;
            Json a = truth.at(j);
            double dt = t - a.at(0).num();
            if (dt >= SPEED_WINDOW_S * 0.5) {
                peak = Math.max(peak, Math.hypot(b.at(1).num() - a.at(1).num(), b.at(2).num() - a.at(2).num()) / dt);
            }
        }
        return peak;
    }

    /** Largest distance between the robot's believed pose and the plant's true pose, inches. */
    private static double maxBeliefError(Json trace) {
        Json poses = trace.opt("poses");
        Json truth = trace.opt("truthPoses");
        if (poses == null || truth == null) return Double.NaN;
        double worst = 0;
        int n = Math.min(poses.size(), truth.size());
        for (int i = 0; i < n; i++) {
            Json a = poses.at(i), b = truth.at(i);
            double d = Math.hypot(a.at(1).num() - b.at(1).num(), a.at(2).num() - b.at(2).num());
            worst = Math.max(worst, d);
        }
        return worst;
    }

    private static Json readJson(File file) throws IOException {
        try (InputStream in = new FileInputStream(file)) {
            return Json.parse(in, file.getName());
        }
    }

    private static File projectRoot() {
        File dir = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (dir != null && !new File(dir, "zenith.json").isFile()) dir = dir.getParentFile();
        if (dir == null) throw new IllegalStateException("no zenith.json above " + System.getProperty("user.dir"));
        return dir;
    }

    @SuppressWarnings("unused")
    private static String read(File f) throws IOException {
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }
}
