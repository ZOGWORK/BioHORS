package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/** The Shot Lab's fit (ShotFit): it finds grip and drag when the shots allow it, and says so when they do not. */
class ShotFitTest {

    static final Path CSV = new File(PhysicsTipDemoTest.projectRoot(), "docs/data/robot-volleys.csv").toPath();

    /** Made-up volleys from one spot: a known grip (as a scale on the sim's) and drag, 40 rpm ball to ball. */
    private static List<ShotFit.Volley> madeUp(double[] pivot, double distanceIn, double scale, double drag, Random rnd) {
        double[] w = ShotFit.window(pivot, FieldTargets.Cell.SOUTH, drag);
        List<ShotFit.Volley> out = new ArrayList<>();
        for (double sim = w[0] - 160; sim <= w[1] + 160; sim += 40) {
            for (int repeat = 0; repeat < 2; repeat++) {
                ShotFit.Volley v = new ShotFit.Volley();
                v.x = pivot[0];
                v.y = pivot[1];
                v.distanceIn = distanceIn;
                v.wheelRpm = Math.round(sim / scale);
                v.balls = 4;
                for (int b = 0; b < 4; b++) {
                    double s = scale * v.wheelRpm + 40 * rnd.nextGaussian();
                    if (s > w[1]) v.longs++;
                    else if (s >= w[0]) v.made++;
                }
                out.add(v);
            }
        }
        return out;
    }

    private static final double[] NEAR = {-12.75, -9.264 - 40};                    // 40 in straight out
    private static final double[] FAR = {-12.75 - 65 * Math.sqrt(0.5), -9.264 - 65 * Math.sqrt(0.5)};   // 65 in, 45 deg side

    @Test
    void fromTwoDistancesItFindsBothGripAndDrag() {
        double scale = 1.02, drag = 0.0015;
        Random rnd = new Random(36596);
        List<ShotFit.Volley> vs = new ArrayList<>(madeUp(NEAR, 40, scale, drag, rnd));
        vs.addAll(madeUp(FAR, 65, scale, drag, rnd));
        ShotFit.Fit f = ShotFit.fit(vs);
        System.out.println("FIT two distances: " + f.words);
        assertTrue(f.dragKnown, "drag can be told from 40 and 65 in: " + f.words);
        assertEquals(drag, f.drag, 0.0005, "drag within one step of the truth");
        assertEquals(scale * ShotModel.V2_GRIP_EFFICIENCY, f.grip, 0.015 * ShotModel.V2_GRIP_EFFICIENCY, "grip within 1.5 %");
        assertTrue(f.dragLo <= drag && drag <= f.dragHi, "the truth is inside the range that fits about as well");
        assertTrue(f.dragHi - f.dragLo < 0.002, "and the range is narrower than the whole: " + f.dragLo + " to " + f.dragHi);
    }

    @Test
    void fromOneDistanceItSaysItCannotTell() {
        Random rnd = new Random(36596);
        ShotFit.Fit f = ShotFit.fit(madeUp(NEAR, 40, 1.02, 0.0015, rnd));
        System.out.println("FIT one distance: " + f.words);
        assertFalse(f.dragKnown);
        assertEquals(0, f.drag, 0, "drag stays 0");
        assertTrue(String.join(" ", f.words).contains("Drag cannot be worked out yet: shoot from about 40 in and about 65 in"));
        assertTrue(f.gripHi > f.gripLo, "a range, not one number");
    }

    /** The team's real volleys, all from 49 to 56 in: drag cannot be told, and the Lab's robot grip fits. */
    @Test
    void theRealVolleysCannotTellDragAndAgreeWithTheLabsGrip() throws IOException {
        List<ShotFit.Volley> vs = ShotFit.read(CSV);
        assertTrue(vs.size() >= 9);
        ShotFit.Fit f = ShotFit.fit(vs);
        System.out.println("FIT real volleys: " + f.words);
        assertFalse(f.dragKnown, String.join(" ", f.words));
        assertTrue(f.gripLo <= ShotLab.ROBOT_GRIP && ShotLab.ROBOT_GRIP <= f.gripHi,
                "the Lab's grip " + ShotLab.ROBOT_GRIP + " in " + f.gripLo + " to " + f.gripHi);
    }

    @Test
    void aTestShotIsAddedAtTheEndAndTheOldRowsStayReadable() throws IOException {
        Path copy = Files.createTempFile("volleys", ".csv");
        Files.copy(CSV, copy, java.nio.file.StandardCopyOption.REPLACE_EXISTING);
        List<String> before = Files.readAllLines(copy);
        ShotFit.Volley v = new ShotFit.Volley();
        v.distanceIn = 40;
        v.wheelRpm = 3120;
        v.made = 3;
        v.longs = 0;
        v.shorts = 1;
        v.balls = 4;
        v.x = -12.75;
        v.y = -49.3;
        v.note = "test, with a comma";
        ShotFit.append(copy, v);
        List<String> after = Files.readAllLines(copy);
        assertEquals(before, after.subList(0, before.size()), "nothing before it changes");
        List<ShotFit.Volley> read = ShotFit.read(copy);
        ShotFit.Volley last = read.get(read.size() - 1);
        assertEquals(1, last.shortCount());
        assertEquals(-49.3, last.y, 1e-9);
        // RobotVolleysTest's reading: a row starting with a digit, columns 2 to 6.
        String[] c = after.get(after.size() - 1).split(",");
        assertTrue(Character.isDigit(c[0].charAt(0)));
        assertEquals(40, Double.parseDouble(c[2]), 1e-9);
        assertEquals(4, Double.parseDouble(c[6]), 1e-9);
        ShotFit.Volley low = new ShotFit.Volley();
        low.wheelRpm = 2916;
        low.targetRpm = 3350;
        assertTrue(low.wheelLow(), "a wheel well under its target is left out");
        Files.delete(copy);
    }

    /** A realistic session: volleys at the given real rpm from one spot, truth scale 1.0 and this drag. */
    private static List<ShotFit.Volley> session(double[] pivot, double d, double[] rpms, int repeats, double drag, Random rnd) {
        double[] w = ShotFit.window(pivot, FieldTargets.Cell.SOUTH, drag);
        List<ShotFit.Volley> out = new ArrayList<>();
        for (double r : rpms) {
            for (int k = 0; k < repeats; k++) {
                ShotFit.Volley v = new ShotFit.Volley();
                v.x = pivot[0];
                v.y = pivot[1];
                v.distanceIn = d;
                v.wheelRpm = r;
                v.balls = 4;
                for (int b = 0; b < 4; b++) {
                    double sim = r + 50 * rnd.nextGaussian();
                    if (sim > w[1]) v.longs++;
                    else if (sim >= w[0]) v.made++;
                }
                out.add(v);
            }
        }
        return out;
    }

    /** How many shots pin drag down: the doc's test session (40, 52, 60, 66 in) at the Lab's speeds, twice each, then
     *  with a speed 100 rpm under and over too. Truth: drag 0.0015, the sim's grip. Five made-up sessions each. */
    @Test
    @EnabledIfSystemProperty(named = "sim.sweeps", matches = "true")
    void howManyShotsPinDragIsPrinted() {
        double[][] spots = {{-12.75, -9.264 - 40, 40}, {-12.75, -9.264 - 52, 52},
                {-12.75 - 60 * Math.sin(Math.toRadians(30)), -9.264 - 60 * Math.cos(Math.toRadians(30)), 60},
                {-12.75 - 66 * Math.sqrt(0.5), -9.264 - 66 * Math.sqrt(0.5), 66}};
        for (boolean threeSpeeds : new boolean[] {false, true}) {
            for (int seed = 1; seed <= 5; seed++) {
                Random rnd = new Random(seed);
                List<ShotFit.Volley> vs = new ArrayList<>();
                for (double[] sp : spots) {
                    double[] w0 = ShotFit.window(new double[] {sp[0], sp[1]}, FieldTargets.Cell.SOUTH, 0);
                    double mid = Math.round((w0[0] + w0[1]) / 20.0) * 10.0;   // what the Lab says with no drag
                    double[] rpms = threeSpeeds ? new double[] {mid - 100, mid, mid + 100} : new double[] {mid};
                    vs.addAll(session(new double[] {sp[0], sp[1]}, sp[2], rpms, 2, 0.0015, rnd));
                }
                ShotFit.Fit f = ShotFit.fit(vs);
                System.out.printf(java.util.Locale.ROOT, "PIN %s seed %d: %d balls, known %b, drag %.4f (%.4f to %.4f), grip %.4f%n",
                        threeSpeeds ? "three speeds" : "one speed", seed, f.ballsUsed, f.dragKnown, f.drag, f.dragLo, f.dragHi, f.grip);
            }
        }
    }
}
