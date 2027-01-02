package org.firstinspires.ftc.teamcode.aim;

import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/**
 * The Shot Lab's table for the robot (docs/SHOT_LAB.md): where the turret pivot is in, {wheel rpm, hood degrees from
 * vertical, aim point x, y} out. No hardware here: it only reads text. V2TeleOp uses it only with
 * V2Constants.SHOT_MAP_ENABLED (OFF by default), and only where today's shot table would follow the position.
 *
 * <p>The file is plain CSV, written by the Shot Lab after every one of its points has scored in the sim:
 * <pre>
 * # comment lines start with #
 * step_in,4
 * point,RED,SOUTH,-40,-48,3160,21.0,-12.8,-15.3
 * </pre>
 * Points sit on a square grid, step_in apart, one grid per alliance and cell. A position is answered by the straight
 * lines between the four grid points around it; at the table's edge by the ones it has, if they carry at least half
 * the weight (MIN_WEIGHT). Anything else (off the table,
 * a NaN position, a missing or broken file, a number out of range, a NaN in the file) gives null: the caller then
 * uses today's ShotTable and FieldTargets.shotAimPoint, exactly as with the switch off.
 */
public final class ShotMap {

    /** One answer. */
    public static final class Shot {
        public final double rpm, hoodDeg, aimX, aimY;

        public Shot(double rpm, double hoodDeg, double aimX, double aimY) {
            this.rpm = rpm;
            this.hoodDeg = hoodDeg;
            this.aimX = aimX;
            this.aimY = aimY;
        }
    }

    /** Of the four grid points round a position, the ones in the file must carry at least this much of the straight-line
     *  weight, or the answer is nothing. SET BY HAND: a half means the position is at least as near the table as off it. */
    static final double MIN_WEIGHT = 0.5;
    /** Numbers outside these are a broken file, not a shot. SET BY HAND. */
    static final double MIN_RPM = 1000, MAX_RPM = 6000, MIN_HOOD_DEG = 10, MAX_HOOD_DEG = 30, MAX_AIM_FROM_CELL_IN = 30;

    private final double stepIn;
    private final Map<String, double[]> points;

    private ShotMap(double stepIn, Map<String, double[]> points) {
        this.stepIn = stepIn;
        this.points = points;
    }

    /** The map in this text, or null if the text is missing, empty or broken anywhere. */
    public static ShotMap parseOrNull(String text) {
        try {
            return parse(text);
        } catch (RuntimeException e) {
            return null;
        }
    }

    /** The map in this text; throws IllegalArgumentException (with the line) if anything in it is wrong. */
    public static ShotMap parse(String text) {
        if (text == null) throw new IllegalArgumentException("no shot map");
        double step = Double.NaN;
        Map<String, double[]> pts = new HashMap<>();
        int lineNo = 0;
        for (String raw : text.split("\r?\n")) {
            lineNo++;
            String line = raw.trim();
            if (line.isEmpty() || line.startsWith("#")) continue;
            String[] c = line.split(",");
            if (c[0].trim().equals("step_in")) {
                if (c.length != 2) throw bad(lineNo, line);
                step = number(c[1], lineNo, line);
                if (!(step > 0 && step <= 24)) throw bad(lineNo, line);
            } else if (c[0].trim().equals("point")) {
                if (c.length != 9 || Double.isNaN(step)) throw bad(lineNo, line);
                Alliance a = Alliance.valueOf(c[1].trim());
                FieldTargets.Cell cell = FieldTargets.Cell.valueOf(c[2].trim());
                double x = number(c[3], lineNo, line), y = number(c[4], lineNo, line);
                double rpm = number(c[5], lineNo, line), hood = number(c[6], lineNo, line);
                double ax = number(c[7], lineNo, line), ay = number(c[8], lineNo, line);
                double[] m = FieldTargets.cellAimPoint(a, cell);
                if (rpm < MIN_RPM || rpm > MAX_RPM || hood < MIN_HOOD_DEG || hood > MAX_HOOD_DEG
                        || Math.hypot(ax - m[0], ay - m[1]) > MAX_AIM_FROM_CELL_IN) throw bad(lineNo, line);
                long ix = Math.round(x / step), iy = Math.round(y / step);
                if (Math.abs(ix * step - x) > 1e-6 || Math.abs(iy * step - y) > 1e-6) throw bad(lineNo, line);   // off the grid
                pts.put(key(a, cell, ix, iy), new double[] {rpm, hood, ax, ay});
            } else {
                throw bad(lineNo, line);
            }
        }
        if (pts.isEmpty()) throw new IllegalArgumentException("no points in the shot map");
        return new ShotMap(step, pts);
    }

    private static double number(String s, int lineNo, String line) {
        double v;
        try {
            v = Double.parseDouble(s.trim());
        } catch (NumberFormatException e) {
            throw bad(lineNo, line);
        }
        if (Double.isNaN(v) || Double.isInfinite(v)) throw bad(lineNo, line);
        return v;
    }

    private static IllegalArgumentException bad(int lineNo, String line) {
        return new IllegalArgumentException("shot map line " + lineNo + ": " + line);
    }

    private static String key(Alliance a, FieldTargets.Cell c, long ix, long iy) {
        return a.name() + "," + c.name() + "," + ix + "," + iy;
    }

    /** The shot for a turret pivot here, or null (off the table, or a NaN position). */
    public Shot at(Alliance a, FieldTargets.Cell cell, double pivotX, double pivotY) {
        if (a == null || cell == null || !Double.isFinite(pivotX) || !Double.isFinite(pivotY)) return null;
        double gx = pivotX / stepIn, gy = pivotY / stepIn;
        long x0 = (long) Math.floor(gx), y0 = (long) Math.floor(gy);
        double fx = gx - x0, fy = gy - y0;
        double[][] corner = {points.get(key(a, cell, x0, y0)), points.get(key(a, cell, x0 + 1, y0)),
                points.get(key(a, cell, x0, y0 + 1)), points.get(key(a, cell, x0 + 1, y0 + 1))};
        double[] weight = {(1 - fx) * (1 - fy), fx * (1 - fy), (1 - fx) * fy, fx * fy};
        // At the table's edge (by a wall) some corners are missing: the ones there share the weight, as long as they
        // carry at least MIN_WEIGHT of it. Standing on or next to a missing point gives nothing.
        double total = 0;
        double[] v = new double[4];
        for (int k = 0; k < 4; k++) {
            if (corner[k] == null) continue;
            total += weight[k];
            for (int i = 0; i < 4; i++) v[i] += weight[k] * corner[k][i];
        }
        if (total < MIN_WEIGHT) return null;
        for (int i = 0; i < 4; i++) v[i] /= total;
        return new Shot(v[0], v[1], v[2], v[3]);
    }

    /** How many points the file has. */
    public int size() {
        return points.size();
    }

    @Override
    public String toString() {
        return String.format(Locale.ROOT, "ShotMap(%d points, %.1f in apart)", points.size(), stepIn);
    }
}
