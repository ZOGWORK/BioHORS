package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.auto.V2AutoPoses;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.field.GamePieceTracker;
import org.junit.jupiter.api.Test;

import java.util.Locale;

/**
 * The V2 hood sweep in physics mode: single real balls from the V2 auto's three shooting spots
 * into the physics hive (BiobuzzHive), at every hood angle and exit speed, with the turret aimed
 * at the cell (V2's shot geometry: BioHorsV2Sim.pollenLaunch). For each hood angle it finds the
 * exit speeds that seat a ball from all three spots; the auto uses one flywheel speed for every
 * spot, so the angle with the widest shared window is the most forgiving.
 *
 * Speeds are ball exit speeds (in/s), not rpm: how fast the ball leaves at a given rpm (the grip,
 * ShotModel.GRIP_EFFICIENCY) is a PLACEHOLDER until a shot is filmed.
 */
class V2HoodSweepTest {

    /** The fixed-hood candidates (16-19, 2026-12-09) and the old servo hood's range. */
    static final double[] HOODS_DEG = {15, 16, 17, 18, 19, 22, 26, 30, 34, 38, 42};
    static final int SPEED_MIN = 100, SPEED_MAX = 400, SPEED_STEP = 2;

    /** RED's spots and the cell each shoots into (the cell up when it shoots). */
    static final Object[][] SPOTS = {
            {"preload", V2AutoPoses.SCORE_PRELOAD, false},
            {"north", V2AutoPoses.SCORE_NORTH, true},
            {"south", V2AutoPoses.SCORE_SOUTH, false},
    };

    /** True if one ball leaving at speed (in/s), hood deg back from vertical, from spot seats in the up cell. */
    static boolean seats(Pose spot, boolean north, double hoodDeg, double speedInPerS) {
        GamePieceTracker tracker = BiobuzzHiveTest.tracker(BiobuzzHive.body(true));
        tracker.setBodyMotion(BiobuzzHive.bodyName(true), BiobuzzHive.angleWithUp(north), 0.0);
        double h = spot.heading();
        double px = spot.x() + Math.cos(h) * V2Constants.TURRET_X_OFFSET_IN;
        double py = spot.y() + Math.sin(h) * V2Constants.TURRET_X_OFFSET_IN;
        double[] cell = FieldTargets.cellAimPoint(Alliance.RED, north ? FieldTargets.Cell.NORTH : FieldTargets.Cell.SOUTH);
        double aim = Math.atan2(cell[1] - py, cell[0] - px);
        double rpm = speedInPerS / ShotModel.exitSpeed(1.0);
        double[] l = ShotModel.launch(px, py, aim, rpm, BioHorsV2Sim.SHOT_EXIT_FORWARD_IN, 0.0,
                BioHorsV2Sim.SHOT_EXIT_UP_IN, 90.0 - hoodDeg, 0, 0);
        int id = tracker.addHeldPiece("pollen", BiobuzzHiveTest.R);
        tracker.launch(id, "shot", l[0], l[1], l[2], l[3], l[4], l[5]);
        for (double t = 0; t < 3.0; t += 0.02) tracker.advance(0.02);
        return BiobuzzHive.cellName(true, north).equals(tracker.getPiece(id).getSeatedCellName());
    }

    /** {lowest, highest} speed of the longest run of seating speeds shared by every spot, or null. */
    static int[] sharedWindow(double hoodDeg) {
        int bestLo = -1, bestHi = -1, lo = -1;
        for (int v = SPEED_MIN; v <= SPEED_MAX + SPEED_STEP; v += SPEED_STEP) {
            boolean all = v <= SPEED_MAX;
            for (int i = 0; all && i < SPOTS.length; i++) all = seats((Pose) SPOTS[i][1], (Boolean) SPOTS[i][2], hoodDeg, v);
            if (all && lo < 0) lo = v;
            if (!all && lo >= 0) {
                if (v - SPEED_STEP - lo > bestHi - bestLo) {
                    bestLo = lo;
                    bestHi = v - SPEED_STEP;
                }
                lo = -1;
            }
        }
        return bestLo < 0 ? null : new int[] {bestLo, bestHi};
    }

    /** The table: each spot's seating speeds, and the shared window, per hood angle. */
    @Test
    void sweepIsPrinted() {
        int[] best = null;
        double bestHood = Double.NaN;
        for (double hood : HOODS_DEG) {
            StringBuilder row = new StringBuilder(String.format(Locale.ROOT, "HOOD %4.0f deg (launch %2.0f):", hood, 90 - hood));
            for (Object[] s : SPOTS) {
                int first = -1, last = -1;
                for (int v = SPEED_MIN; v <= SPEED_MAX; v += SPEED_STEP) {
                    if (seats((Pose) s[1], (Boolean) s[2], hood, v)) {
                        if (first < 0) first = v;
                        last = v;
                    }
                }
                row.append(String.format(Locale.ROOT, "  %s %s", s[0], first < 0 ? "none" : first + "-" + last));
            }
            int[] w = sharedWindow(hood);
            row.append(w == null ? "  SHARED none" : String.format(Locale.ROOT, "  SHARED %d-%d (%d wide)", w[0], w[1], w[1] - w[0]));
            System.out.println(row);
            if (w != null && (best == null || w[1] - w[0] > best[1] - best[0])) {
                best = w;
                bestHood = hood;
            }
        }
        System.out.println(best == null ? "HOOD BEST none"
                : String.format(Locale.ROOT, "HOOD BEST %.0f deg, %d-%d in/s", bestHood, best[0], best[1]));
        assertTrue(best != null, "no hood angle seats a ball from all three V2 spots at one speed");
    }

    /**
     * The whole auto in physics at each hood angle with a shared window, the ball at that window's
     * middle speed. The robot's code runs in its own classloader at its own hood and rpm, so the
     * what-if is set on the sim side: the hood's angle at the auto's servo position (HOOD_MIN_DEG)
     * and the grip that turns the auto's rpm into that speed. Both are put back.
     */
    @Test
    void wholeAutoAtEachHoodIsPrinted() throws java.io.IOException {
        double savedMin = V2Constants.HOOD_MIN_DEG, savedGrip = ShotModel.GRIP_EFFICIENCY;
        boolean savedBoost = V2Constants.AUTO_VOLLEY_BOOST;
        V2Constants.AUTO_VOLLEY_BOOST = false;   // no per-shot dip in the sim to make up (V2AutoMatchTest)
        int atBuilt = -1;
        try {
            for (double hood : HOODS_DEG) {
                int[] w = sharedWindow(hood);
                if (w == null) {
                    System.out.printf(Locale.ROOT, "AUTO HOOD %.0f deg: no shared window%n", hood);
                    continue;
                }
                double speed = (w[0] + w[1]) / 2.0;
                V2Constants.HOOD_MIN_DEG = hood;
                ShotModel.GRIP_EFFICIENCY = savedGrip * speed / ShotModel.exitSpeed(V2Constants.AUTO_SHOOTER_RPM);
                V2AutoMatchTest.Run r = V2AutoMatchTest.run(Alliance.RED, "hood" + (int) hood, true);
                System.out.printf(Locale.ROOT, "AUTO HOOD %.0f deg at %.0f in/s: scored %d, missed %d, tips %d at %s%n",
                        hood, speed, r.match.scored(), r.match.missed(), r.match.tips(), r.match.tipTimes());
                if (hood == savedMin) atBuilt = r.match.scored();
                ShotModel.GRIP_EFFICIENCY = savedGrip;
            }
        } finally {
            V2Constants.HOOD_MIN_DEG = savedMin;
            ShotModel.GRIP_EFFICIENCY = savedGrip;
            V2Constants.AUTO_VOLLEY_BOOST = savedBoost;
        }
        // A guaranteed 2 tips: 4 into tip 1 and 8 into tip 2; the 4 assurance pollen after it reach a
        // cell that has swung away (V2AutoMatchTest.assertTwoTipsAssured).
        assertTrue(atBuilt == 12, "the whole auto at the built hood (" + savedMin + " deg) scored " + atBuilt);
    }

    /**
     * Where on RED's south shooting quarter (outboard of the cell face, own half) a ball scores:
     * a printed map, one cell per 6 in, robot facing north, turret aimed. Each cell shows the
     * seating speeds (in/s) at the built hood (V2Constants.HOOD_MIN_DEG); '*' marks spots the auto's
     * own shot (ShotModel.v2ExitSpeed(V2Constants.AUTO_SHOOTER_RPM)) scores from.
     * The north quarter is its mirror.
     */
    @Test
    void whereTheShotScoresFromIsPrinted() {
        double hood = V2Constants.HOOD_MIN_DEG, autoSpeed = ShotModel.v2ExitSpeed(V2Constants.AUTO_SHOOTER_RPM);
        for (double y = -64; y <= -24; y += 6) {
            StringBuilder row = new StringBuilder(String.format(Locale.ROOT, "MAP y %4.0f:", y));
            for (double x = -64; x <= -4; x += 6) {
                Pose spot = new Pose(x, y, Math.PI / 2);
                int first = -1, last = -1;
                for (int v = 120; v <= 320; v += 4) {
                    if (seats(spot, false, hood, v)) {
                        if (first < 0) first = v;
                        last = v;
                    }
                }
                boolean auto = seats(spot, false, hood, autoSpeed);
                row.append(String.format(Locale.ROOT, " %s%-8s", auto ? "*" : " ", first < 0 ? "--" : first + "-" + last));
            }
            System.out.println(row);
        }
        StringBuilder xs = new StringBuilder("MAP x     :");
        for (double x = -64; x <= -4; x += 6) xs.append(String.format(Locale.ROOT, "  %-8.0f", x));
        System.out.println(xs);
    }

    /**
     * The auto's own shot at the built hood: the ball leaving at AUTO_SHOOTER_RPM's speed seats from
     * every one of the auto's three spots. Fails if the hood angle changes without the rpm (at 16
     * deg the auto's 210 in/s shot is under the 212-216 window).
     */
    @Test
    void theAutosShotScoresFromEverySpotAtTheBuiltHood() {
        double speed = ShotModel.v2ExitSpeed(V2Constants.AUTO_SHOOTER_RPM);
        for (Object[] s : SPOTS) {
            assertTrue(seats((Pose) s[1], (Boolean) s[2], V2Constants.HOOD_MIN_DEG, speed),
                    String.format(Locale.ROOT, "%.0f in/s at %.0f deg misses from the %s spot", speed, V2Constants.HOOD_MIN_DEG, s[0]));
        }
    }

    /**
     * The auto's rpm sits well inside the built hood's shared window, not at its edge: at least a
     * quarter of the window's width from each end, so a little real-world speed sag still scores.
     * Fails at the 22 deg hood's 2800 rpm (208 in/s, 2 in/s from the 206 edge of 18 deg's 206-214).
     */
    @Test
    void theAutosShotIsNearTheMiddleOfTheBuiltHoodsWindow() {
        double speed = ShotModel.v2ExitSpeed(V2Constants.AUTO_SHOOTER_RPM);
        int[] w = sharedWindow(V2Constants.HOOD_MIN_DEG);
        assertTrue(w != null, "no shared window at the built hood");
        double margin = (w[1] - w[0]) / 4.0;
        assertTrue(speed - w[0] >= margin && w[1] - speed >= margin,
                String.format(Locale.ROOT, "%.1f in/s is within %.1f in/s of the %d-%d window's edge", speed, margin, w[0], w[1]));
    }

    /** A ball fired well short of the window falls short: the sweep's 'seats' can say no. */
    @Test
    void aSlowBallDoesNotSeat() {
        Object[] s = SPOTS[0];
        assertTrue(!seats((Pose) s[1], (Boolean) s[2], 22, 120), "a 120 in/s ball seated from 54 in out");
    }
}
