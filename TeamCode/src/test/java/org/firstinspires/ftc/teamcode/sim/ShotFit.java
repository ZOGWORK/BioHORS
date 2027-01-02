package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.stream.IntStream;

/**
 * The Shot Lab's test shots and its fit (docs/SHOT_LAB.md): which grip and air drag best explain real volleys, read
 * from docs/data/robot-volleys.csv. The idea is RobotVolleysTest's: at each volley's spot the sim has a range of
 * wheel speeds that score; a ball's real speed times (grip / the sim's grip), plus some ball-to-ball spread, lands
 * inside that range (made), above it (long) or below it (short). The fit is the grip and drag that make what was
 * called most likely. It is honest about what it cannot tell: from one distance many grip and drag pairs explain the
 * shots equally well, so drag is then reported as not known and left at 0.
 */
public final class ShotFit {

    /** The CSV's columns: the first seven are the original format and must stay; the rest are optional. */
    public static final String HEADER = "run,at_s,distance_in,wheel_rpm,made,long,balls,x_in,y_in,hood_servo,short,target_rpm,note";
    /** The hood the fit assumes (the code's assumption while it does not move). NEEDS MEASUREMENT. */
    static final double HOOD_DEG = ShotLab.FIXED_HOOD_DEG;
    /** The drags tried, per inch: 0 to 0.003 (a pollen's 0.5 rho Cd A / m is about 0.0008 to 0.0018). */
    static final double[] DRAGS = {0, 0.0005, 0.001, 0.0015, 0.002, 0.0025, 0.003};
    /** Ball-to-ball spread of the launch speed, sim rpm, fitted too (RobotVolleysTest's). */
    static final double[] SPREAD_RPM = {30, 50, 80, 120};
    /** Sim speed = scale x real speed; grip = scale x V2_GRIP_EFFICIENCY. */
    static final double SCALE_LO = 0.90, SCALE_HI = 1.12, SCALE_STEP = 0.002;
    /** Pairs whose log-likelihood is within this of the best "fit about as well". SET BY HAND (about 95 % for two
     *  numbers, grip and drag). */
    static final double ABOUT_AS_WELL = 3.0;
    /** Drag counts as worked out only if what fits about as well is at most this wide, per inch, and not at the top
     *  of DRAGS. SET BY HAND (ShotFitTest.howManyShotsPinDragIsPrinted: 32 balls at one speed per spot often gave
     *  0.0005 to 0.003, which is not knowing). */
    static final double DRAG_KNOWN_WIDTH = 0.001;
    /** A volley whose wheel was this far under its target is left out: the wheel, not the air, decided it. SET BY HAND. */
    static final double WHEEL_LOW_RPM = 150;
    /** Drag needs shots at least this far apart in distance, inches. SET BY HAND. */
    static final double SPREAD_NEEDED_IN = 15;
    /** The speeds tried for each scoring window, sim rpm. */
    static final int WINDOW_LO = 2400, WINDOW_HI = 4600, WINDOW_STEP = 20;

    private ShotFit() {
    }

    /** One volley (or one test shot). Optional numbers are NaN, or -1 for the short count, when the row has none. */
    public static final class Volley {
        /** A number, as RobotVolleysTest skips any row that does not start with a digit: 0 for a Lab entry. */
        public String run = "0", note = "";
        public double atS, distanceIn, wheelRpm, x = Double.NaN, y = Double.NaN, hoodServo = Double.NaN, targetRpm = Double.NaN;
        public int made, longs, balls, shorts = -1;

        public int shortCount() {
            return shorts >= 0 ? shorts : Math.max(0, balls - made - longs);
        }

        /** The turret pivot, RED's frame: the row's x, y, or straight out from RED's south cell at its distance. */
        public double[] pivot() {
            if (!Double.isNaN(x) && !Double.isNaN(y)) return new double[] {x, y};
            double[] c = FieldTargets.cellAimPoint(Alliance.RED, FieldTargets.Cell.SOUTH);
            return new double[] {c[0], c[1] - distanceIn};
        }

        public FieldTargets.Cell cell() {
            return pivot()[1] > 0 ? FieldTargets.Cell.NORTH : FieldTargets.Cell.SOUTH;
        }

        /** Left out of a fit: the wheel was well under its target, or the note says so. */
        public boolean wheelLow() {
            return (!Double.isNaN(targetRpm) && wheelRpm < targetRpm - WHEEL_LOW_RPM) || note.toLowerCase(Locale.ROOT).contains("wheel low");
        }

        String csv() {
            return String.format(Locale.ROOT, "%s,%.0f,%.1f,%.0f,%d,%d,%d,%s,%s,%s,%d,%s,%s", run, atS, distanceIn, wheelRpm, made, longs, balls,
                    opt(x), opt(y), opt(hoodServo), shortCount(), opt(targetRpm), note.replace(',', ';'));
        }

        private static String opt(double v) {
            return Double.isNaN(v) ? "" : String.format(Locale.ROOT, "%.1f", v);
        }
    }

    public static List<Volley> read(Path csv) throws IOException {
        List<Volley> out = new ArrayList<>();
        if (!Files.exists(csv)) return out;
        for (String line : Files.readAllLines(csv, StandardCharsets.UTF_8)) {
            if (line.isEmpty() || !Character.isDigit(line.charAt(0))) continue;   // as RobotVolleysTest reads it
            String[] c = line.split(",", -1);
            if (c.length < 7) continue;
            Volley v = new Volley();
            v.run = c[0];
            v.atS = num(c[1]);
            v.distanceIn = num(c[2]);
            v.wheelRpm = num(c[3]);
            v.made = (int) num(c[4]);
            v.longs = (int) num(c[5]);
            v.balls = (int) num(c[6]);
            if (c.length > 7) v.x = num(c[7]);
            if (c.length > 8) v.y = num(c[8]);
            if (c.length > 9) v.hoodServo = num(c[9]);
            if (c.length > 10 && !c[10].trim().isEmpty()) v.shorts = (int) num(c[10]);
            if (c.length > 11) v.targetRpm = num(c[11]);
            if (c.length > 12) v.note = c[12];
            out.add(v);
        }
        return out;
    }

    private static double num(String s) {
        s = s.trim();
        return s.isEmpty() ? Double.NaN : Double.parseDouble(s);
    }

    /** Adds a row at the end of the CSV, keeping everything already there. */
    public static void append(Path csv, Volley v) throws IOException {
        if (!Files.exists(csv)) Files.write(csv, Collections.singletonList(HEADER), StandardCharsets.UTF_8);
        List<String> lines = Files.readAllLines(csv, StandardCharsets.UTF_8);
        String last = lines.isEmpty() ? "" : lines.get(lines.size() - 1);
        String row = v.csv() + System.lineSeparator();
        byte[] bytes = Files.readAllBytes(csv);
        boolean endsWithNewline = bytes.length == 0 || bytes[bytes.length - 1] == '\n';
        Files.write(csv, ((endsWithNewline || last.isEmpty() ? "" : System.lineSeparator()) + row).getBytes(StandardCharsets.UTF_8),
                StandardOpenOption.APPEND);
    }

    /** What the fit found. */
    public static final class Fit {
        public int volleysUsed, ballsUsed, leftOut;
        public double nearestIn = Double.NaN, farthestIn = Double.NaN;
        public double grip = Double.NaN, gripLo = Double.NaN, gripHi = Double.NaN;
        /** The best drag, and the range that fits about as well; dragKnown false means: use 0, it cannot be told. */
        public double drag, dragLo, dragHi;
        public boolean dragKnown;
        public double spreadRpm;
        public List<String> words = new ArrayList<>();
    }

    /** {lowest, highest} sim rpm (at V2_GRIP_EFFICIENCY) that scores from this pivot with this drag; null if none. */
    static double[] window(double[] pivot, FieldTargets.Cell cell, double drag) {
        double[] aim = FieldTargets.shotAimPoint(Alliance.RED, cell);
        ShotCalc.Shot s = new ShotCalc.Shot().pivot(pivot[0], pivot[1]).target(Alliance.RED, cell).aim(aim[0], aim[1])
                .hood(HOOD_DEG).drag(drag);
        int n = (WINDOW_HI - WINDOW_LO) / WINDOW_STEP + 1;
        boolean[] ok = new boolean[n];
        IntStream.range(0, n).parallel().forEach(i -> ok[i] = ShotCalc.seats(s.copy().rpm(WINDOW_LO + WINDOW_STEP * i)));
        int lo = -1, hi = -1;
        for (int i = 0; i < n; i++) {
            if (ok[i]) {
                if (lo < 0) lo = i;
                hi = i;
            }
        }
        return lo < 0 ? null : new double[] {WINDOW_LO + WINDOW_STEP * lo, WINDOW_LO + WINDOW_STEP * hi};
    }

    /** Below z on a normal curve (Abramowitz and Stegun 26.2.17), as RobotVolleysTest. */
    static double below(double z) {
        if (z < 0) return 1 - below(-z);
        double t = 1 / (1 + 0.2316419 * z);
        return 1 - Math.exp(-z * z / 2) / Math.sqrt(2 * Math.PI)
                * t * (0.319381530 + t * (-0.356563782 + t * (1.781477937 + t * (-1.821255978 + t * 1.330274429))));
    }

    /** The log-likelihood of the volleys with these windows, this scale and spread. */
    static double logLikelihood(List<Volley> vs, List<double[]> windows, double scale, double spread) {
        double fit = 0;
        for (int i = 0; i < vs.size(); i++) {
            Volley v = vs.get(i);
            double[] w = windows.get(i);
            if (w == null) {
                fit += v.made * Math.log(1e-6);
                continue;
            }
            double fast = below((w[1] - scale * v.wheelRpm) / spread), slow = below((w[0] - scale * v.wheelRpm) / spread);
            fit += v.made * Math.log(Math.max(1e-6, fast - slow)) + v.longs * Math.log(Math.max(1e-6, 1 - fast))
                    + v.shortCount() * Math.log(Math.max(1e-6, slow));
        }
        return fit;
    }

    /** Finds grip, then drag, that best explain these volleys, and how sure it can be. */
    public static Fit fit(List<Volley> all) {
        Fit f = new Fit();
        List<Volley> vs = new ArrayList<>();
        for (Volley v : all) {
            if (v.wheelLow()) f.leftOut++;
            else if (v.balls > 0) vs.add(v);
        }
        f.volleysUsed = vs.size();
        for (Volley v : vs) {
            f.ballsUsed += v.balls;
            f.nearestIn = Double.isNaN(f.nearestIn) ? v.distanceIn : Math.min(f.nearestIn, v.distanceIn);
            f.farthestIn = Double.isNaN(f.farthestIn) ? v.distanceIn : Math.max(f.farthestIn, v.distanceIn);
        }
        if (vs.isEmpty()) {
            f.words.add("No test shots to fit yet.");
            return f;
        }
        // Windows: one per distinct spot and drag, shared by volleys from the same spot.
        Map<String, double[]> cache = new HashMap<>();
        double[][] ll = new double[DRAGS.length][];
        int scales = (int) Math.round((SCALE_HI - SCALE_LO) / SCALE_STEP) + 1;
        double best = Double.NEGATIVE_INFINITY;
        int bestD = 0, bestS = 0;
        double bestSpread = SPREAD_RPM[0];
        for (int d = 0; d < DRAGS.length; d++) {
            List<double[]> windows = new ArrayList<>();
            for (Volley v : vs) {
                double[] p = v.pivot();
                String key = String.format(Locale.ROOT, "%.1f,%.1f,%d", p[0], p[1], d);
                if (!cache.containsKey(key)) cache.put(key, window(p, v.cell(), DRAGS[d]));
                windows.add(cache.get(key));
            }
            ll[d] = new double[scales];
            for (int s = 0; s < scales; s++) {
                double scale = SCALE_LO + SCALE_STEP * s, m = Double.NEGATIVE_INFINITY;
                for (double spread : SPREAD_RPM) {
                    double l = logLikelihood(vs, windows, scale, spread);
                    if (l > m) m = l;
                    if (l > best) {
                        best = l;
                        bestD = d;
                        bestS = s;
                        bestSpread = spread;
                    }
                }
                ll[d][s] = m;
            }
        }
        // Everything within ABOUT_AS_WELL of the best.
        double gLo = Double.MAX_VALUE, gHi = -Double.MAX_VALUE, dLo = Double.MAX_VALUE, dHi = -Double.MAX_VALUE;
        double gLo0 = Double.MAX_VALUE, gHi0 = -Double.MAX_VALUE, best0 = Double.NEGATIVE_INFINITY;
        int best0S = 0;
        for (int d = 0; d < DRAGS.length; d++) {
            for (int s = 0; s < scales; s++) {
                double g = (SCALE_LO + SCALE_STEP * s) * ShotModel.V2_GRIP_EFFICIENCY;
                if (ll[d][s] >= best - ABOUT_AS_WELL) {
                    gLo = Math.min(gLo, g);
                    gHi = Math.max(gHi, g);
                    dLo = Math.min(dLo, DRAGS[d]);
                    dHi = Math.max(dHi, DRAGS[d]);
                }
                if (d == 0 && ll[0][s] > best0) {
                    best0 = ll[0][s];
                    best0S = s;
                }
            }
        }
        for (int s = 0; s < scales; s++) {
            double g = (SCALE_LO + SCALE_STEP * s) * ShotModel.V2_GRIP_EFFICIENCY;
            if (ll[0][s] >= best0 - ABOUT_AS_WELL) {
                gLo0 = Math.min(gLo0, g);
                gHi0 = Math.max(gHi0, g);
            }
        }
        f.spreadRpm = bestSpread;
        boolean spreadOut = f.farthestIn - f.nearestIn >= SPREAD_NEEDED_IN;
        boolean pinned = dHi - dLo <= DRAG_KNOWN_WIDTH + 1e-12 && dHi < DRAGS[DRAGS.length - 1];
        f.dragKnown = spreadOut && pinned;
        f.words.add(String.format(Locale.ROOT, "Used %d volleys, %d balls, from %.0f to %.0f in%s.", f.volleysUsed, f.ballsUsed,
                f.nearestIn, f.farthestIn, f.leftOut > 0 ? String.format(Locale.ROOT, " (%d left out: the wheel was well under its target)", f.leftOut) : ""));
        if (f.dragKnown) {
            f.drag = DRAGS[bestD];
            f.dragLo = dLo;
            f.dragHi = dHi;
            f.grip = (SCALE_LO + SCALE_STEP * bestS) * ShotModel.V2_GRIP_EFFICIENCY;
            f.gripLo = gLo;
            f.gripHi = gHi;
            f.words.add(String.format(Locale.ROOT, "Grip %.4f and drag %.4f per inch fit best.", f.grip, f.drag));
            f.words.add(String.format(Locale.ROOT, "About as good: grip %.4f to %.4f, drag %.4f to %.4f.", gLo, gHi, dLo, dHi));
        } else {
            // Drag cannot be told: keep it at 0 and give the grip that fits best with no drag.
            f.drag = 0;
            f.dragLo = dLo;
            f.dragHi = dHi;
            f.grip = (SCALE_LO + SCALE_STEP * best0S) * ShotModel.V2_GRIP_EFFICIENCY;
            f.gripLo = gLo0;
            f.gripHi = gHi0;
            f.words.add(String.format(Locale.ROOT, "Grip %.4f fits best with no drag (%.4f to %.4f about as well).", f.grip, gLo0, gHi0));
            f.words.add(spreadOut
                    ? String.format(Locale.ROOT, "Drag cannot be worked out yet: every drag from %.4f to %.4f fits about as well. Shoot more volleys from the nearest and farthest spots. Drag stays 0.", dLo, dHi)
                    : "Drag cannot be worked out yet: shoot from about 40 in and about 65 in. Drag stays 0.");
            if (dLo > 0) f.words.add(String.format(Locale.ROOT, "The shots do say there is some drag: at least %.4f per inch.", dLo));
            f.words.add(String.format(Locale.ROOT, "With drag, grip %.4f to %.4f fits about as well: grip and drag trade off.", gLo, gHi));
        }
        return f;
    }
}
