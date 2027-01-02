package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.horizon36596.simloop.field.GamePieceTracker;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.stream.IntStream;

/** ShotCalc, the one shot everything asks (docs/SHOT_LAB.md). */
class ShotCalcTest {

    private static final double[] SOUTH = FieldTargets.cellAimPoint(Alliance.RED, FieldTargets.Cell.SOUTH);

    /** A pivot d inches from RED's south cell, bearing deg west of straight south. */
    static double[] spot(double d, double bearingDeg) {
        return new double[] {SOUTH[0] - d * Math.sin(Math.toRadians(bearingDeg)), SOUTH[1] - d * Math.cos(Math.toRadians(bearingDeg))};
    }

    private static ShotCalc.Shot shot(double[] p, double hood, double rpm) {
        return new ShotCalc.Shot().pivot(p[0], p[1]).hood(hood).rpm(rpm);
    }

    /**
     * ShotTableTest.seats as it was at 455ea3a, frozen here as the reference: drag 0 must give the same answers.
     * Not used for anything else.
     */
    private static boolean seatsAtTheBase(double[] p, double hoodDeg, double rpm, double yawErrDeg) {
        double[] cell = SOUTH;
        GamePieceTracker tracker = BiobuzzHiveTest.tracker(BiobuzzHive.body(true));
        tracker.setBodyMotion(BiobuzzHive.bodyName(true), BiobuzzHive.angleWithUp(false), 0.0);
        double aim = Math.atan2(cell[1] - p[1], cell[0] - p[0]) + Math.toRadians(yawErrDeg);
        double[] e = ShotModel.adjustableExit(hoodDeg);
        double[] l = ShotModel.launch(p[0], p[1], aim, ShotModel.v2ExitSpeed(rpm) / ShotModel.exitSpeed(1.0),
                e[0], 0.0, e[1], 90.0 - hoodDeg, 0, 0);
        int id = tracker.addHeldPiece("pollen", BiobuzzHiveTest.R);
        tracker.launch(id, "shot", l[0], l[1], l[2], l[3], l[4], l[5]);
        for (double t = 0; t < 2.4; t += 0.02) tracker.advance(0.02);
        return BiobuzzHive.cellName(true, false).equals(tracker.getPiece(id).getSeatedCellName());
    }

    @Test
    void withNoDragItAnswersAsTheOldSeatsDid() {
        List<double[]> grid = new ArrayList<>();
        for (int d = 36; d <= 72; d += 6) {
            for (int b : new int[] {0, 30, 60}) {
                for (int rpm : new int[] {3000, 3200, 3400}) for (int err : new int[] {0, 2}) grid.add(new double[] {d, b, rpm, err});
            }
        }
        long[] counts = grid.parallelStream().mapToLong(g -> {
            double[] p = spot(g[0], g[1]);
            boolean now = ShotCalc.seats(shot(p, 21, g[2]).yawErr(g[3])), then = seatsAtTheBase(p, 21, g[2], g[3]);
            assertEquals(then, now, "at " + java.util.Arrays.toString(g));
            return now ? 1 : 0;
        }).toArray();
        long in = java.util.Arrays.stream(counts).sum();
        assertTrue(in > 5 && in < grid.size() - 5, "the grid has shots in and out: " + in + " of " + grid.size());
    }

    /** The slowest scoring speed, 20 rpm steps, from 2600 to 4600; 0 if none. */
    private static int slowest(double[] p, double drag) {
        return IntStream.rangeClosed(130, 230).parallel().map(r -> r * 20)
                .filter(r -> ShotCalc.seats(shot(p, 21, r).drag(drag))).min().orElse(0);
    }

    @Test
    void moreDragNeverNeedsLessSpeed() {
        for (double[] p : new double[][] {spot(44, 0), spot(60, 20)}) {
            int last = 0;
            for (double drag : new double[] {0, 0.001, 0.002}) {
                int s = slowest(p, drag);
                assertTrue(s > 0, "something scores at drag " + drag);
                assertTrue(s >= last, "drag " + drag + " scored from " + s + " rpm, less drag needed " + last);
                last = s;
            }
        }
    }

    @Test
    void aBallThroughTheMiddleHasMoreRoomThanOneNearTheEdge() {
        double[] p = spot(52, 0);
        ShotCalc.Result middle = ShotCalc.shoot(shot(p, 21, 3190).aimAtMiddle());
        ShotCalc.Result edge = ShotCalc.shoot(shot(p, 21, 3190).aim(SOUTH[0] + 7, SOUTH[1]));
        assertTrue(middle.scored, "the middle shot scores");
        assertTrue(middle.spareIn > 0, "with room: " + middle.spareIn);
        assertTrue(middle.spareIn > edge.spareIn + 1, "middle " + middle.spareIn + " edge " + edge.spareIn);
        assertEquals(0, middle.crossAcrossIn, 0.3, "straight on, through the middle across");
    }

    @Test
    void redAndBlueMirror() {
        for (double[] g : new double[][] {{48, 0, 3200, 21}, {56, 40, 3280, 19}, {64, 20, 3400, 23}}) {
            double[] p = spot(g[0], g[1]);
            ShotCalc.Result red = ShotCalc.shoot(shot(p, g[3], g[2]));
            // BLUE is RED turned half a turn about the field's centre: RED's south cell is BLUE's north one.
            ShotCalc.Result blue = ShotCalc.shoot(shot(new double[] {-p[0], -p[1]}, g[3], g[2]).target(Alliance.BLUE, FieldTargets.Cell.NORTH));
            assertEquals(red.scored, blue.scored);
            assertEquals(red.spareIn, blue.spareIn, 1e-6);
            assertEquals(red.flightTimeS, blue.flightTimeS, 1e-9);
            assertEquals(red.crossUpIn, blue.crossUpIn, 1e-6);
            assertEquals(red.crossAcrossIn, -blue.crossAcrossIn, 1e-6, "across is field +X, which BLUE turns round");
        }
    }

    /** A ball that crosses the opening's plane clear of it (further out than its own radius) cannot bounce in. */
    @Test
    void aBallClearOfTheOpeningMisses() {
        List<double[]> grid = new ArrayList<>();
        for (int rpm = 2600; rpm <= 4000; rpm += 200) for (int err = -12; err <= 12; err += 4) grid.add(new double[] {rpm, err});
        double[] p = spot(52, 20);
        List<String> clear = new ArrayList<>(), offTheRim = new ArrayList<>();
        grid.parallelStream().forEach(g -> {
            ShotCalc.Result r = ShotCalc.shoot(shot(p, 21, g[0]).yawErr(g[1]));
            synchronized (clear) {
                if (r.spareIn < -2 * ShotCalc.BALL_RADIUS_IN) {
                    clear.add(g[0] + "/" + g[1]);
                    assertFalse(r.scored, "clear of the opening yet scored: " + java.util.Arrays.toString(g));
                }
                if (r.scored && r.spareIn < 0) offTheRim.add(g[0] + "/" + g[1]);
            }
        });
        System.out.println("CLEAR misses " + clear.size() + "; scored off the rim " + offTheRim);
        assertTrue(clear.size() >= 10, "the grid has shots clear of the opening: " + clear);
    }

    /** SimLoop's drag is a = -k |v| v per inch: the free path (integrated here) follows the physics until it hits something. */
    @Test
    void theFreePathFollowsThePhysicsInFlight() {
        for (double drag : new double[] {0, 0.0015}) {
            ShotCalc.Shot s = shot(spot(56, 0), 21, 3400).drag(drag);
            ShotCalc.Result physics = ShotCalc.shoot(s), free = ShotCalc.quickArc(s);
            for (int i = 0; i <= 25; i++) {   // the first half second, before it meets the hive
                for (int a = 0; a < 3; a++) assertEquals(physics.flight[3 * i + a], free.flight[3 * i + a], 0.15, "drag " + drag + " tick " + i);
            }
        }
        ShotCalc.Shot s = shot(spot(56, 0), 21, 3400);
        assertTrue(ShotCalc.quickArc(s.copy().drag(0.0015)).crossUpIn < ShotCalc.quickArc(s).crossUpIn - 1, "drag pulls it down");
    }

    @Test
    void theOpeningsFrameIsTheHivesOwn() {
        GamePieceTracker t = ShotCalc.tracker(Alliance.RED, FieldTargets.Cell.SOUTH, 0);
        double[] f = new double[3];
        String hive = BiobuzzHive.bodyName(true);
        t.getWorld().getKinematicBody(hive).toField(t.getBodyAngleRad(hive), 10, -BiobuzzHive.OUTER_FACE_Y_IN, BiobuzzHive.CELL_HEIGHT_IN, f);
        double[] o = ShotCalc.toOpening(true, false, f[0], f[1], f[2]);
        assertEquals(10, o[0], 1e-9);
        assertEquals(0, o[1], 1e-9);
        assertEquals(BiobuzzHive.CELL_HEIGHT_IN, o[2], 1e-9);
        assertEquals(53.5, f[2] - BiobuzzHive.CELL_HEIGHT_IN * Math.cos(BiobuzzHive.TILT_RAD), 0.2, "the lip, manual Fig 9-10");
        assertEquals(ShotCalc.spare(0, 0), Math.min(BiobuzzHive.HALF_WIDTH_X_IN, BiobuzzHive.CELL_HEIGHT_IN / 2) - 1.4, 1e-9);
        assertEquals(-1.4, ShotCalc.spare(BiobuzzHive.HALF_WIDTH_X_IN, 0), 1e-9, "centre on the rim");
    }

    /**
     * Phase 1's question: how far does the scoring speed move with drag? Hood 21 deg (the fixed hood as the code
     * assumes it), aimed at the cell's middle, RED south, at 40, 52, 60 and 72 in. Prints each window and its middle.
     */
    @Test
    @EnabledIfSystemProperty(named = "sim.sweeps", matches = "true")
    void dragSweepIsPrinted() {
        // 0.5 rho Cd A / m, per inch, for a 2.8 in ball: rho 1.2 kg/m^3 (SPEC, sea-level air), Cd 0.4 to 0.6 (APPROX, a
        // smooth sphere is about 0.47), m 20 to 30 g (the AndyMark listing's 0.055 lb is 25 g).
        double area = Math.PI / 4 * Math.pow(2.8 * 0.0254, 2);
        for (double grams : new double[] {20, 25, 30}) {
            StringBuilder row = new StringBuilder(String.format(Locale.ROOT, "DRAG k for %2.0f g:", grams));
            for (double cd : new double[] {0.4, 0.47, 0.6}) {
                row.append(String.format(Locale.ROOT, "  Cd %.2f -> %.5f /in", cd, 0.5 * 1.2 * cd * area / (grams / 1000) * 0.0254));
            }
            System.out.println(row);
        }
        double[][] spots = {{40, 0}, {52, 0}, {60, 0}, {72, 45}};
        for (double[] sp : spots) {
            double[] p = spot(sp[0], sp[1]);
            StringBuilder row = new StringBuilder(String.format(Locale.ROOT, "DRAG %2.0f in (%2.0f deg side):", sp[0], sp[1]));
            for (double drag : new double[] {0, 0.0005, 0.001, 0.0015, 0.002}) {
                int[] ok = IntStream.rangeClosed(120, 260).parallel().map(r -> r * 20)
                        .filter(r -> ShotCalc.seats(shot(p, 21, r).drag(drag))).sorted().toArray();
                row.append(ok.length == 0 ? String.format(Locale.ROOT, "  k=%.4f none", drag)
                        : String.format(Locale.ROOT, "  k=%.4f %d-%d (mid %d)", drag, ok[0], ok[ok.length - 1], (ok[0] + ok[ok.length - 1]) / 2));
            }
            System.out.println(row);
        }
    }
}
