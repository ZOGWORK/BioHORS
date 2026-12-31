package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.firstinspires.ftc.teamcode.aim.ShotTable;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.stream.IntStream;

/**
 * The robot's real volleys (docs/data/robot-volleys.csv) against this sim: which real wheel speed is the sim's best
 * one at 52 in, given what went in and what went long? The shot table's speed there must agree. Add rows as you
 * shoot; if this then fails, set ShotTable.RPM_SCALE from the speed it prints.
 */
class RobotVolleysTest {

    private static final int HOOD_DEG = 21;   // ShotTable.FIXED_HOOD_RPM's; the answer moves under 15 rpm from 19 to 25
    private static final double[] SPREAD_RPM = {30, 50, 80, 120};   // ball to ball, fitted too

    /** The slowest and fastest sim speeds that score from here, rpm. */
    private static double[] window(double distanceIn) {
        double[] p = {-12.75, -9.264 - distanceIn};   // straight out from RED's south cell (SPEC)
        int[] ok = IntStream.rangeClosed(140, 190).parallel().map(r -> r * 20)
                .filter(r -> ShotTableTest.seats(p, HOOD_DEG, r, 0)).sorted().toArray();
        return new double[] {ok[0], ok[ok.length - 1]};
    }

    /** Below z on a normal curve (Abramowitz and Stegun 26.2.17). */
    private static double below(double z) {
        if (z < 0) return 1 - below(-z);
        double t = 1 / (1 + 0.2316419 * z);
        return 1 - Math.exp(-z * z / 2) / Math.sqrt(2 * Math.PI)
                * t * (0.319381530 + t * (-0.356563782 + t * (1.781477937 + t * (-1.821255978 + t * 1.330274429))));
    }

    /** The real wheel speed at the middle of the sim's scoring window at 52 in that best explains the volleys. */
    private static double bestRpmAt52(List<double[]> volleys) {
        double best = Double.NEGATIVE_INFINITY, bestScale = Double.NaN;
        List<double[]> windows = new ArrayList<>();
        for (double[] v : volleys) windows.add(window(v[0]));
        for (double scale = 0.90; scale <= 1.12; scale += 0.002) {   // sim speed = scale x real speed
            for (double spread : SPREAD_RPM) {
                double fit = 0;
                for (int i = 0; i < volleys.size(); i++) {
                    double[] v = volleys.get(i), w = windows.get(i);
                    double fast = below((w[1] - scale * v[1]) / spread), slow = below((w[0] - scale * v[1]) / spread);
                    fit += v[2] * Math.log(Math.max(1e-6, fast - slow)) + v[3] * Math.log(Math.max(1e-6, 1 - fast))
                            + (v[4] - v[2] - v[3]) * Math.log(Math.max(1e-6, slow));
                }
                if (fit > best) {
                    best = fit;
                    bestScale = scale;
                }
            }
        }
        double[] at52 = window(52);
        return (at52[0] + at52[1]) / 2 / bestScale;
    }

    @Test
    void theShotTableAgreesWithTheRobotsVolleys() throws IOException {
        List<double[]> volleys = new ArrayList<>();
        for (String line : Files.readAllLines(new File(PhysicsTipDemoTest.projectRoot(), "docs/data/robot-volleys.csv").toPath())) {
            if (line.isEmpty() || !Character.isDigit(line.charAt(0))) continue;
            String[] c = line.split(",");
            volleys.add(new double[] {Double.parseDouble(c[2]), Double.parseDouble(c[3]), Double.parseDouble(c[4]),
                    Double.parseDouble(c[5]), Double.parseDouble(c[6])});
        }
        assertTrue(volleys.size() >= 9, "the volleys are read: " + volleys.size());
        double best = bestRpmAt52(volleys);
        System.out.printf(Locale.ROOT, "ROBOT %d volleys: best at 52 in %.0f rpm, the table has %.0f%n", volleys.size(), best, ShotTable.fixedHoodRpmAt(52));
        assertEquals(best, ShotTable.fixedHoodRpmAt(52), 30, "the table's speed at 52 in");
    }
}
