package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.firstinspires.ftc.teamcode.aim.AimController;
import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.stream.IntStream;

/**
 * Phase 5 of the Shot Lab (docs/SHOT_LAB.md), a report only: what V2Constants.BALL_GROUND_SPEED_IN_PER_S (0, off, on
 * the robot, and it stays 0) would be from ShotCalc's flight times, and how many shots go in while the robot strafes
 * with the lead off, on with that one number, and on with a flight time for each distance. The lead is the robot's
 * own, AimController.leadAimPoint. Each spot's speed is the middle of what scores there standing still (hood 21, the
 * robot's grip, no drag), so only the aim changes.
 */
class ShotLeadTest {

    private static final double[] CELL = FieldTargets.cellAimPoint(Alliance.RED, FieldTargets.Cell.SOUTH);
    private static final double[] AIM = FieldTargets.shotAimPoint(Alliance.RED, FieldTargets.Cell.SOUTH);

    /** {distance, bearing deg} spots across the shooting area, on the field. */
    static List<double[]> spots() {
        List<double[]> out = new ArrayList<>();
        for (int d = 46; d <= 70; d += 6) {
            for (int b = 0; b <= 50; b += 25) {
                double x = CELL[0] - d * Math.sin(Math.toRadians(b)), y = CELL[1] - d * Math.cos(Math.toRadians(b));
                if (x >= -62.5 && y >= -62.5) out.add(new double[] {x, y, d, b});
            }
        }
        return out;
    }

    static ShotCalc.Shot still(double x, double y) {
        ShotCalc.Shot s = new ShotCalc.Shot().pivot(x, y).aim(AIM[0], AIM[1]).hood(21).grip(ShotLab.ROBOT_GRIP);
        int[] w = ShotLab.window(s);
        return w == null ? null : s.rpm((w[0] + w[1]) / 2.0);
    }

    /** Horizontal distance to the aim point over the flight time to the opening, in/s, standing still. */
    static double groundSpeed(ShotCalc.Shot s) {
        ShotCalc.Result r = ShotCalc.quickArc(s);
        return Math.hypot(s.aimX - s.pivotX, s.aimY - s.pivotY) / r.flightTimeS;
    }

    /** The one number: the ground speed averaged over the spots. */
    static double oneNumber(List<double[]> spots) {
        return spots.stream().mapToDouble(p -> groundSpeed(still(p[0], p[1]))).average().orElse(Double.NaN);
    }

    /** How many of the spots x 4 strafe directions score at this speed, with the lead given a ground speed (0: off; NaN:
     *  each spot's own). */
    static int scored(List<double[]> spots, double speedInPerS, double leadGroundSpeed) {
        return scored(spots, speedInPerS, leadGroundSpeed, new double[][] {{1, 0}, {-1, 0}, {0, 1}, {0, -1}});
    }

    static int scored(List<double[]> spots, double speedInPerS, double leadGroundSpeed, double[][] dirs) {
        return IntStream.range(0, spots.size() * dirs.length).parallel().map(i -> {
            double[] p = spots.get(i / dirs.length), v = dirs[i % dirs.length];
            ShotCalc.Shot s = still(p[0], p[1]);
            double vx = v[0] * speedInPerS, vy = v[1] * speedInPerS;
            double g = Double.isNaN(leadGroundSpeed) ? groundSpeed(s) : leadGroundSpeed;
            double[] aim = AimController.leadAimPoint(p[0], p[1], vx, vy, AIM[0], AIM[1], g);
            return ShotCalc.seats(s.copy().aim(aim[0], aim[1]).robotVelocity(vx, vy)) ? 1 : 0;
        }).sum();
    }

    /** The lead with the Lab's one number never does worse than no lead at 40 in/s, and helps. */
    @Test
    void theLeadHelpsAStrafingRobot() {
        List<double[]> spots = spots();
        double g = oneNumber(spots);
        int off = scored(spots, 40, 0), on = scored(spots, 40, g);
        System.out.printf(Locale.ROOT, "LEAD 40 in/s: off %d, one number (%.0f in/s) %d of %d%n", off, g, on, 4 * spots.size());
        assertTrue(on > off, "the lead helps: " + off + " -> " + on);
    }

    @Test
    @EnabledIfSystemProperty(named = "sim.sweeps", matches = "true")
    void theLeadIsPrinted() {
        List<double[]> spots = spots();
        for (double[] p : spots) {
            ShotCalc.Shot s = still(p[0], p[1]);
            ShotCalc.Result r = ShotCalc.quickArc(s);
            System.out.printf(Locale.ROOT, "FLIGHT %2.0f in, %2.0f deg side: %4.0f rpm, %.3f s to the opening, ground speed %.0f in/s%n",
                    p[2], p[3], s.rpm, r.flightTimeS, groundSpeed(s));
        }
        double g = oneNumber(spots);
        System.out.printf(Locale.ROOT, "LEAD one number: %.0f in/s%n", g);
        for (double v : new double[] {20, 40}) {
            System.out.printf(Locale.ROOT, "LEAD %2.0f in/s: off %d, one number %d, per distance %d, of %d%n", v, scored(spots, v, 0),
                    scored(spots, v, g), scored(spots, v, Double.NaN), 4 * spots.size());
            double[][] across = {{1, 0}, {-1, 0}}, along = {{0, 1}, {0, -1}};
            System.out.printf(Locale.ROOT, "LEAD %2.0f in/s across the field (x): off %d, on %d of %d; toward / away (y): off %d, on %d of %d%n", v,
                    scored(spots, v, 0, across), scored(spots, v, g, across), 2 * spots.size(), scored(spots, v, 0, along),
                    scored(spots, v, g, along), 2 * spots.size());
            double cap = AimController.MAX_LEAD_RAD;
            try {
                AimController.MAX_LEAD_RAD = Math.toRadians(30);   // this test only: what the 10 deg limit costs
                System.out.printf(Locale.ROOT, "LEAD %2.0f in/s with the lead limit at 30 deg: across %d of %d, all %d of %d%n", v,
                        scored(spots, v, g, across), 2 * spots.size(), scored(spots, v, g), 4 * spots.size());
            } finally {
                AimController.MAX_LEAD_RAD = cap;
            }
        }
    }
}
