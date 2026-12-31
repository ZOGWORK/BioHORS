package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.field.GamePieceTracker;
import org.horizon36596.simloop.loop.RunResult;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.stream.IntStream;

/**
 * The adjustable hood's shot table (aim/ShotTable) against real-ball physics: each shot leaves where the
 * CAD says (ShotModel.adjustableExit) and must seat in the physics hive (BiobuzzHive). The sweep the
 * table was read from prints with -Dsim.sweeps=true. The last test runs V2TeleOp itself with the table
 * on and fires real volleys; its replays are build/sim/shot-table-&lt;spot&gt;.rlog.
 */
class ShotTableTest {

    private static final double[] CELL = FieldTargets.cellAimPoint(Alliance.RED, FieldTargets.Cell.SOUTH);
    /** The table is set for shots up to this far off the cell's straight-on (south) line, degrees. */
    private static final int MAX_BEARING_DEG = 60;

    private double robotsScale;

    /** The table as found in this sim; RPM_SCALE is the real robot's correction, set by the team. */
    @BeforeEach
    void unscaled() {
        robotsScale = ShotTable.RPM_SCALE;
        ShotTable.RPM_SCALE = 1.0;
    }

    @Test
    void theScaleRaisesEverySpeed() {
        ShotTable.RPM_SCALE = 1.04;
        assertEquals(3380, ShotTable.rpmAt(Double.NaN), 1e-9);
        assertEquals(3480, ShotTable.rpmAt(200), 1e-9);
    }

    @AfterEach
    void clear() {
        ShotTable.RPM_SCALE = robotsScale;
        OpMode.blackboard.clear();
    }

    /** True if one ball from a turret pivot at (px, py) seats in RED's south cell. */
    static boolean seats(double[] p, double hoodDeg, double rpm, double yawErrDeg) {
        return seats(p, false, hoodDeg, rpm, yawErrDeg);
    }

    /** The same into RED's north or south cell, whichever is up. */
    private static boolean seats(double[] p, boolean north, double hoodDeg, double rpm, double yawErrDeg) {
        double[] cell = FieldTargets.cellAimPoint(Alliance.RED, north ? FieldTargets.Cell.NORTH : FieldTargets.Cell.SOUTH);
        GamePieceTracker tracker = BiobuzzHiveTest.tracker(BiobuzzHive.body(true));
        tracker.setBodyMotion(BiobuzzHive.bodyName(true), BiobuzzHive.angleWithUp(north), 0.0);
        double aim = Math.atan2(cell[1] - p[1], cell[0] - p[0]) + Math.toRadians(yawErrDeg);
        double[] e = ShotModel.adjustableExit(hoodDeg);
        double[] l = ShotModel.launch(p[0], p[1], aim, ShotModel.v2ExitSpeed(rpm) / ShotModel.exitSpeed(1.0),
                e[0], 0.0, e[1], 90.0 - hoodDeg, 0, 0);
        int id = tracker.addHeldPiece("pollen", BiobuzzHiveTest.R);
        tracker.launch(id, "shot", l[0], l[1], l[2], l[3], l[4], l[5]);
        for (double t = 0; t < 2.4; t += 0.02) tracker.advance(0.02);
        return BiobuzzHive.cellName(true, north).equals(tracker.getPiece(id).getSeatedCellName());
    }

    /** A turret pivot d inches from the cell, bearing deg west of straight south; null off the shooting area. */
    private static double[] spot(double d, double bearingDeg) {
        double x = CELL[0] - d * Math.sin(Math.toRadians(bearingDeg)), y = CELL[1] - d * Math.cos(Math.toRadians(bearingDeg));
        return x < -62.5 || y < -62.5 || y > -21.6 ? null : new double[] {x, y};
    }

    private static List<double[]> spots(double stepIn) {
        List<double[]> out = new ArrayList<>();
        for (double d = 36; d <= 71; d += stepIn) {
            for (int b = 0; b <= MAX_BEARING_DEG; b += 10) {
                double[] p = spot(d, b);
                if (p != null) out.add(new double[] {p[0], p[1], d, b});
            }
        }
        double[] corner = {-62.5, -62.5};
        out.add(new double[] {corner[0], corner[1], Math.hypot(CELL[0] - corner[0], CELL[1] - corner[1]), 43});
        return out;
    }

    /** Every spot, on the rows and between them, scores; and still does with the speed or the aim a little off. */
    @Test
    void theTableScoresFromTheWholeShootingAreaWithRoomForError() {
        double[][] errors = {{0, 0, 0}, {-50, 0, 0}, {50, 0, 0}, {0, -0.5, 0}, {0, 0.5, 0}, {0, 0, -1}, {0, 0, 1}};
        List<double[]> spots = spots(2.0);
        List<String> missed = new ArrayList<>();
        int perfect = 0;
        for (double[] s : spots) {
            double hood = ShotTable.hoodDegAt(s[2]), rpm = ShotTable.rpmAt(s[2]);
            for (double[] e : errors) {
                // From the side inside 38 in only the perfect shot scores: 15 deg is the hood's steepest.
                if (e != errors[0] && s[2] < 38 && s[3] > 50) continue;
                boolean in = seats(s, hood + e[1], rpm + e[0], e[2]);
                if (in && e == errors[0]) perfect++;
                if (!in) missed.add(String.format(Locale.ROOT, "%.0f in, %.0f deg side: rpm %+.0f hood %+.1f aim %+.0f",
                        s[2], s[3], e[0], e[1], e[2]));
            }
        }
        System.out.printf(Locale.ROOT, "TABLE spots %d scored %d; with errors missed %d of %d: %s%n", spots.size(), perfect,
                missed.size(), (spots.size() - 1) * errors.length + 1, missed);
        assertEquals(spots.size(), perfect, "the table's own shot misses: " + missed);
        assertTrue(missed.isEmpty(), "misses with a small error: " + missed);
    }

    /** From well to the side, aimed as the teleops aim (FieldTargets.shotAimPoint), shots score with room for error;
     *  aimed at the cell's middle about a fifth of them hit its near wall. Both cells. */
    @Test
    void fromTheSideTheTeleopsAimScoresWhereTheMiddleHitsTheWall() {
        double[][] errors = {{0, 0}, {-50, 0}, {50, 0}, {0, -1}, {0, 1}};
        int shots = 0, middle = 0;
        List<String> missed = new ArrayList<>();
        for (boolean north : new boolean[] {false, true}) {
            FieldTargets.Cell cell = north ? FieldTargets.Cell.NORTH : FieldTargets.Cell.SOUTH;
            double[] c = FieldTargets.cellAimPoint(Alliance.RED, cell), a = FieldTargets.shotAimPoint(Alliance.RED, cell);
            for (int d = 44; d <= 56; d += 4) {
                for (int b = 60; b <= 70; b += 5) {
                    double[] p = {c[0] - d * Math.sin(Math.toRadians(b)), c[1] + (north ? d : -d) * Math.cos(Math.toRadians(b))};
                    double turn = Math.toDegrees(Math.atan2(a[1] - p[1], a[0] - p[0]) - Math.atan2(c[1] - p[1], c[0] - p[0]));
                    for (double[] e : errors) {
                        shots++;
                        if (seats(p, north, ShotTable.hoodDegAt(d), ShotTable.rpmAt(d) + e[0], e[1])) middle++;
                        if (!seats(p, north, ShotTable.hoodDegAt(d), ShotTable.rpmAt(d) + e[0], turn + e[1])) {
                            missed.add(String.format(Locale.ROOT, "%s %d in %d deg: rpm %+.0f aim %+.0f", cell, d, b, e[0], e[1]));
                        }
                    }
                }
            }
        }
        System.out.printf(Locale.ROOT, "SIDE %d shots: middle %d, teleops' aim %d; missed %s%n", shots, middle, shots - missed.size(), missed);
        assertTrue(missed.isEmpty(), "missed from the side: " + missed);
        assertTrue(middle < 0.85 * shots, "the shift matters here: the middle scored " + middle + " of " + shots);
    }

    /** The fixed hood's speeds score from 44 in to the corner, from every side up to 60 deg, a little off too. */
    @Test
    void theFixedHoodsSpeedsScoreFrom44InchesOut() {
        double[] a = FieldTargets.shotAimPoint(Alliance.RED, FieldTargets.Cell.SOUTH);
        List<String> missed = new ArrayList<>();
        for (int d = 44; d <= 72; d += 2) {
            for (int b = 0; b <= 60; b += 20) {
                double[] p = {CELL[0] - d * Math.sin(Math.toRadians(b)), CELL[1] - d * Math.cos(Math.toRadians(b))};
                double turn = Math.toDegrees(Math.atan2(a[1] - p[1], a[0] - p[0]) - Math.atan2(CELL[1] - p[1], CELL[0] - p[0]));
                for (double off : new double[] {-40, 0, 40}) {
                    double rpm = ShotTable.fixedHoodRpmAt(d) * 3190 / 3250 + off;   // back to this sim's speeds
                    if (!seats(p, 21, rpm, turn)) missed.add(d + " in " + b + " deg " + off);
                }
            }
        }
        assertTrue(missed.isEmpty(), "missed: " + missed);
        assertTrue(!seats(spot(71, 43), 21, 3190, 0), "the 52 in speed falls short from the corner");
        assertEquals(3250, ShotTable.fixedHoodRpmAt(129), 1e-9, "a lost position: the default speed");
    }

    /** The auto's angle and speed with the new shooter, from the auto spots' distances. */
    @Test
    void theAutosFixedShotScoresFromItsOwnDistances() {
        for (double d : new double[] {47, 50, 54}) {
            for (int b : new int[] {0, 20, 40}) {
                double[] p = spot(d, b);
                if (p == null) continue;
                assertTrue(seats(p, V2Constants.HOOD_AUTO_DEG, V2Constants.AUTO_SHOOTER_RPM, 0), d + " in, " + b + " deg side");
            }
        }
    }

    /** The angle matters: the corner's flat hood misses from close in, and the close hood is no use at the corner's speed. */
    @Test
    void theWrongRowMisses() {
        assertTrue(!seats(spot(36, 0), 25, ShotTable.rpmAt(71), 0), "the corner's shot scored from 36 in");
        assertTrue(!seats(spot(68, 40), 15, ShotTable.rpmAt(36), 0), "the close shot scored from 68 in");
    }

    @Test
    void betweenRowsIsAStraightLineAndBeyondTheEndsHolds() {
        assertEquals(16.0, ShotTable.hoodDegAt(42), 1e-9, "halfway from 15 (40 in) to 17 (44 in)");
        assertEquals(3240, ShotTable.rpmAt(50), 1e-9, "3235 between 3220 and 3250, to the nearest 10");
        assertEquals(15, ShotTable.hoodDegAt(10), 1e-9);
        assertEquals(25, ShotTable.hoodDegAt(200), 1e-9);
        assertEquals(3250, ShotTable.rpmAt(Double.NaN), 1e-9, "no pose: the 52 in row");
        assertEquals(ShotTable.DISTANCE_IN.length, ShotTable.HOOD_DEG.length);
        assertEquals(ShotTable.DISTANCE_IN.length, ShotTable.RPM.length);
        for (int i = 1; i < ShotTable.DISTANCE_IN.length; i++) assertTrue(ShotTable.DISTANCE_IN[i] > ShotTable.DISTANCE_IN[i - 1]);
        for (double h : ShotTable.HOOD_DEG) assertTrue(h >= V2Constants.HOOD_STEEP_DEG && h <= V2Constants.HOOD_FLAT_DEG);
    }

    /** V2TeleOp itself, table on, parked at each spot with 2 pollen: Y, and both real balls go in. */
    @Test
    void teleopSetsTheHoodAndSpeedFromTheDistanceAndScores() throws IOException {
        double corner = teleop("corner", -62.5, -62.4, 0.0);
        double middle = teleop("middle", -40.0, -50.0, 0.0);
        double close = teleop("close", -20.0, -46.0, Math.PI / 2);
        teleop("side", -61.0, -22.2, 0.0);   // 75 deg to the side: aimed at the cell's middle, both hit its wall
        assertTrue(corner > middle && middle > close, "the hood flattens with distance: " + close + " " + middle + " " + corner);
    }

    /** Runs one spot; returns the hood's true angle at the first shot. */
    private static double teleop(String name, double x, double y, double h) throws IOException {
        double savedGrip = ShotModel.GRIP_EFFICIENCY;
        ShotModel.GRIP_EFFICIENCY = ShotModel.V2_GRIP_EFFICIENCY;
        try {
            BioHorsV2Sim sim = new BioHorsV2Sim();
            sim.adjustableHood = true;
            V2TeleOpSimTest.startAt(sim, x, y, h);
            OpMode.blackboard.put(ConfiguredV2TeleOp.SHOT_TABLE, true);
            OpMode.blackboard.put(ConfiguredV2TeleOp.DESIGNED_HOOD, true);
            OpMode.blackboard.put(ConfiguredV2TeleOp.TWO_MOTORS, true);   // the new shooter has both
            // The sim flywheel has no per-shot dip, so the volley's boost would only overspeed the later pollen.
            OpMode.blackboard.put(ConfiguredV2TeleOp.VOLLEY_BOOST_RPM, 0.0);
            File root = PhysicsTipDemoTest.projectRoot();
            File assets = new File(root, "TeamCode/src/main/assets/autos");
            BiobuzzMatch match = new BiobuzzMatch(sim, PhysicsTipDemoTest.readJson(new File(assets, "biobuzz.field.json")),
                    PhysicsTipDemoTest.readJson(new File(assets, "robot-v2.json")), true, 2).usePhysics();
            Path rlog = new File(root, "TeamCode/build/sim/shot-table-" + name + ".rlog").toPath();
            Files.createDirectories(rlog.getParent());
            double[] atShot = {Double.NaN, Double.NaN};
            double[] pivot = {x + Math.cos(h) * V2Constants.TURRET_X_OFFSET_IN, y + Math.sin(h) * V2Constants.TURRET_X_OFFSET_IN};
            double distance = Math.hypot(CELL[0] - pivot[0], CELL[1] - pivot[1]);
            OpModeRunner.forTeamClass(ConfiguredV2TeleOp.CLASS, sim.hardwareMap)
                    .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                    .keepBlackboard(true)
                    .initLoopTicks(25)
                    .activeTicks(400)
                    .gamepads((p, t, g1, g2) -> g1.y = p == OpModePhase.ACTIVE && t >= 50 && t < 53)
                    .eachTick(dt -> {
                        sim.step(dt);
                        match.step(dt);
                        if (Double.isNaN(atShot[0]) && match.launched() > 0) {
                            atShot[0] = sim.hoodDeg();
                            atShot[1] = sim.shooterRpm();
                            assertEquals(sim.shooter.getPower(), sim.shooter2.getPower(), 1e-9, "both motors get the same power");
                            assertTrue(sim.shooter2.getPower() > 0.3, "and it is driving");
                            assertTrue(sim.shooter.getDirection() != sim.shooter2.getDirection(), "mounted facing each other: opposite directions");
                        }
                    })
                    .runLogged(BioHorsSim.ROBOT_CONFIG, rlog);
            RunResult run = RunResult.fromRlog("shot-table-" + name, rlog, 100);
            System.out.printf(Locale.ROOT, "TELEOP %s %.1f in: hood %.1f deg, %.0f rpm, scored %.0f of 2%n", name, distance,
                    atShot[0], atShot[1], run.finalValue("RealOutputs/Match/scored"));
            assertEquals(2.0, run.finalValue("RealOutputs/Match/scored"), 1e-9, name + ": both pollen in the cell");
            assertEquals(ShotTable.hoodDegAt(distance), atShot[0], 0.7, name + ": the real hood angle (0.6 deg is the servo's deadband)");
            assertEquals(ShotTable.rpmAt(distance), atShot[1], 80, name + ": the flywheel's speed at the first shot");
            return atShot[0];
        } finally {
            ShotModel.GRIP_EFFICIENCY = savedGrip;
        }
    }

    /** The table over the whole of RED's half, every 4 in, both cells: build/sim/shot-map.csv. */
    @Test
    @EnabledIfSystemProperty(named = "sim.sweeps", matches = "true")
    void mapIsWritten() throws IOException {
        List<double[]> grid = new ArrayList<>();
        for (int north = 0; north <= 1; north++) {
            for (double x = -62; x <= -2; x += 4) for (double y = 22; y <= 62; y += 4) grid.add(new double[] {x, north == 1 ? y : -y, north});
        }
        double[][] errors = {{-50, 0, 0}, {50, 0, 0}, {0, -0.5, 0}, {0, 0.5, 0}, {0, 0, -1}, {0, 0, 1}};
        List<String> rows = grid.parallelStream().map(g -> {
            boolean north = g[2] == 1;
            double[] c = FieldTargets.cellAimPoint(Alliance.RED, north ? FieldTargets.Cell.NORTH : FieldTargets.Cell.SOUTH);
            double d = Math.hypot(c[0] - g[0], c[1] - g[1]), side = Math.toDegrees(Math.atan2(Math.abs(c[0] - g[0]), Math.abs(c[1] - g[1])));
            double hood = ShotTable.hoodDegAt(d), rpm = ShotTable.rpmAt(d);
            int safe = 0;
            for (double[] e : errors) if (seats(g, north, hood + e[1], rpm + e[0], e[2])) safe++;
            double pos = DesignedHood.STEEPEST + (hood - 15) / 10 * (DesignedHood.LOWEST - DesignedHood.STEEPEST);
            return String.format(Locale.ROOT, "%.0f,%.0f,%s,%.1f,%.0f,%.2f,%.4f,%.0f,%d,%d,%d", g[0], g[1], north ? "N" : "S", d, side, hood, pos, rpm,
                    seats(g, north, hood, rpm, 0) ? 1 : 0, safe, seats(g, north, 25, 2000, 0) || seats(g, north, 15, 2000, 0) ? 1 : 0);
        }).collect(java.util.stream.Collectors.toList());
        rows.add(0, "x,y,cell,distance_in,side_deg,hood_deg,hood_pos,rpm,scores,safe_of_6,scores_at_2000rpm");
        Path out = new File(PhysicsTipDemoTest.projectRoot(), "TeamCode/build/sim/shot-map.csv").toPath();
        Files.createDirectories(out.getParent());
        Files.write(out, rows);
    }

    /** The sweep behind the table: the scoring rpm for each distance, hood angle and side (0 to 80 deg). */
    @Test
    @EnabledIfSystemProperty(named = "sim.sweeps", matches = "true")
    void sweepIsPrinted() {
        for (int d = 28; d <= 72; d += 4) {
            for (int hood = 15; hood <= 25; hood += 2) {
                StringBuilder row = new StringBuilder(String.format(Locale.ROOT, "SWEEP %d in, hood %d:", d, hood));
                for (int b = 0; b <= 80; b += 10) {
                    double[] p = spot(d, b);
                    int deg = hood;
                    int[] ok = p == null ? new int[0] : IntStream.rangeClosed(130, 200).parallel().map(r -> r * 20)
                            .filter(r -> seats(p, deg, r, 0)).sorted().toArray();
                    row.append(String.format(Locale.ROOT, " %10s", p == null ? "-" : ok.length == 0 ? "none" : ok[0] + "-" + ok[ok.length - 1]));
                }
                System.out.println(row);
            }
        }
    }

    /** The sweep behind FieldTargets.AIM_TOWARD_OPENING_IN: how many of 21 speeds (+-250 rpm) score with the aim
     *  point that far from the cell's middle toward its opening, by side angle, over 36 to 68 in and three hoods. */
    @Test
    @EnabledIfSystemProperty(named = "sim.sweeps", matches = "true")
    void openingAimSweepIsPrinted() {
        for (double in = 0; in <= 10; in += 1) {
            StringBuilder row = new StringBuilder(String.format(Locale.ROOT, "OPENING %4.1f in:", in));
            for (int b = 0; b <= 80; b += 10) {
                double total = 0;
                int worst = 99, n = 0;
                for (int d = 36; d <= 68; d += 8) {
                    double[] p = {CELL[0] - d * Math.sin(Math.toRadians(b)), CELL[1] - d * Math.cos(Math.toRadians(b))};
                    double yaw = Math.toDegrees(Math.atan2(CELL[1] - in - p[1], CELL[0] - p[0]) - Math.atan2(CELL[1] - p[1], CELL[0] - p[0]));
                    for (int off = -2; off <= 2; off += 2) {
                        double hood = Math.max(15, Math.min(25, ShotTable.hoodDegAt(d) + off)), rpm = ShotTable.rpmAt(d);
                        int ok = (int) IntStream.rangeClosed(-10, 10).parallel().filter(k -> seats(p, hood, rpm + k * 25, yaw)).count();
                        total += ok;
                        worst = Math.min(worst, ok);
                        n++;
                    }
                }
                row.append(String.format(Locale.ROOT, "  %d deg %.1f/%d", b, total / n, worst));
            }
            System.out.println(row);
        }
    }

    /** The sweep behind ShotTable.FIXED_HOOD_RPM: with the hood at one angle, the speeds that score at each distance
     *  from every side up to 60 deg, aimed as the teleops aim, and their middle. */
    @Test
    @EnabledIfSystemProperty(named = "sim.sweeps", matches = "true")
    void fixedHoodSweepIsPrinted() {
        double[] a = FieldTargets.shotAimPoint(Alliance.RED, FieldTargets.Cell.SOUTH);
        for (int hood = 15; hood <= 25; hood += 2) {
            int deg = hood;
            StringBuilder row = new StringBuilder("FIXED hood " + hood + ":");
            for (int d = 32; d <= 72; d += 4) {
                int dist = d;
                int[] ok = IntStream.rangeClosed(140, 210).parallel().map(r -> r * 20).filter(r -> {
                    for (int b = 0; b <= 60; b += 20) {
                        double[] p = {CELL[0] - dist * Math.sin(Math.toRadians(b)), CELL[1] - dist * Math.cos(Math.toRadians(b))};
                        double turn = Math.toDegrees(Math.atan2(a[1] - p[1], a[0] - p[0]) - Math.atan2(CELL[1] - p[1], CELL[0] - p[0]));
                        if (!seats(p, deg, r, turn)) return false;
                    }
                    return true;
                }).sorted().toArray();
                row.append(ok.length == 0 ? "  " + d + ":none" : String.format(Locale.ROOT, "  %d:%d-%d(%d)", d, ok[0], ok[ok.length - 1], (ok[0] + ok[ok.length - 1]) / 2));
            }
            System.out.println(row);
        }
    }
}
