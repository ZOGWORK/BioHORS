package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.stream.IntStream;

/**
 * The Shot Lab's saved spots and the table it builds from them for the robot (docs/SHOT_LAB.md, aim/ShotMap).
 * A spot is a turret pivot position with the aim point, wheel speed and hood chosen there. Between spots the values
 * are blended (nearer spots count more). The table is a 4 in grid over the shooting area near the spots; before it
 * is written, every one of its points is shot through the real physics, and it is not written if any misses.
 */
public final class ShotSpots {

    /** The table's grid, inches. SET BY HAND (ShotMap answers between four points, so this is its resolution). */
    public static final double STEP_IN = 4.0;
    /** A grid point further than this from every spot of its cell is left out (the robot uses today's table
     *  there). SET BY HAND: the scoring speed moves about 10 rpm an inch of distance and its range is about 300 rpm
     *  wide, so a spot's speed holds about this far; further, with the fixed hood, one speed cannot cover it. */
    public static final double REACH_IN = 8.0;
    /** Nearer spots count more: weight 1 / distance^POWER. SET BY HAND. */
    static final double POWER = 2.0;
    static final String HEADER = "alliance,cell,x_in,y_in,aim_x_in,aim_y_in,rpm,hood_deg,name";

    private ShotSpots() {
    }

    /** One saved spot: where the turret pivot is, and the shot chosen there. */
    public static final class Spot {
        public Alliance alliance = Alliance.RED;
        public FieldTargets.Cell cell = FieldTargets.Cell.SOUTH;
        public double x, y, aimX, aimY, rpm, hoodDeg;
        public String name = "";

        public Spot copy() {
            Spot s = new Spot();
            s.alliance = alliance;
            s.cell = cell;
            s.x = x;
            s.y = y;
            s.aimX = aimX;
            s.aimY = aimY;
            s.rpm = rpm;
            s.hoodDeg = hoodDeg;
            s.name = name;
            return s;
        }
    }

    public static List<Spot> read(Path file) throws IOException {
        List<Spot> out = new ArrayList<>();
        if (!Files.exists(file)) return out;
        for (String line : Files.readAllLines(file, StandardCharsets.UTF_8)) {
            String t = line.trim();
            if (t.isEmpty() || t.startsWith("#") || t.startsWith("alliance")) continue;
            String[] c = t.split(",", -1);
            Spot s = new Spot();
            s.alliance = Alliance.valueOf(c[0].trim());
            s.cell = FieldTargets.Cell.valueOf(c[1].trim());
            s.x = Double.parseDouble(c[2]);
            s.y = Double.parseDouble(c[3]);
            s.aimX = Double.parseDouble(c[4]);
            s.aimY = Double.parseDouble(c[5]);
            s.rpm = Double.parseDouble(c[6]);
            s.hoodDeg = Double.parseDouble(c[7]);
            s.name = c.length > 8 ? c[8] : "";
            out.add(s);
        }
        return out;
    }

    public static void write(Path file, List<Spot> spots, String comment) throws IOException {
        List<String> lines = new ArrayList<>();
        lines.add("# The Shot Lab's saved spots (docs/SHOT_LAB.md): turret pivot x, y and the shot chosen there. " + comment);
        lines.add(HEADER);
        for (Spot s : spots) {
            lines.add(String.format(Locale.ROOT, "%s,%s,%.1f,%.1f,%.1f,%.1f,%.0f,%.1f,%s", s.alliance, s.cell, s.x, s.y, s.aimX, s.aimY, s.rpm,
                    s.hoodDeg, s.name.replace(',', ' ')));
        }
        if (file.getParent() != null) Files.createDirectories(file.getParent());
        Files.write(file, lines, StandardCharsets.UTF_8);
    }

    /** The blend at a pivot: {rpm, hood, aim x, aim y} from this cell's spots, or null if none is within REACH_IN. */
    public static double[] blend(List<Spot> spots, Alliance a, FieldTargets.Cell c, double x, double y) {
        double w = 0, nearest = Double.MAX_VALUE;
        double[] sum = new double[4];
        for (Spot s : spots) {
            if (s.alliance != a || s.cell != c) continue;
            double d = Math.hypot(s.x - x, s.y - y);
            nearest = Math.min(nearest, d);
            if (d < 1e-6) return new double[] {s.rpm, s.hoodDeg, s.aimX, s.aimY};
            double k = 1 / Math.pow(d, POWER);
            w += k;
            sum[0] += k * s.rpm;
            sum[1] += k * s.hoodDeg;
            sum[2] += k * s.aimX;
            sum[3] += k * s.aimY;
        }
        if (w == 0 || nearest > REACH_IN) return null;
        for (int i = 0; i < 4; i++) sum[i] /= w;
        return sum;
    }

    /** A spot moved to another alliance and cell: the other cell is a reflection (y to -y), the other alliance half a
     *  turn about the field's centre. */
    public static Spot moved(Spot s, Alliance a, FieldTargets.Cell c) {
        Spot m = s.copy();
        double x = s.x, y = s.y, ax = s.aimX, ay = s.aimY;
        // To RED's south cell first, then out to the target.
        if (s.alliance == Alliance.BLUE) {
            x = -x;
            y = -y;
            ax = -ax;
            ay = -ay;
        }
        FieldTargets.Cell asRed = s.alliance == Alliance.BLUE ? s.cell.other() : s.cell;
        if (asRed == FieldTargets.Cell.NORTH) {
            y = -y;
            ay = -ay;
        }
        FieldTargets.Cell targetAsRed = a == Alliance.BLUE ? c.other() : c;
        if (targetAsRed == FieldTargets.Cell.NORTH) {
            y = -y;
            ay = -ay;
        }
        if (a == Alliance.BLUE) {
            x = -x;
            y = -y;
            ax = -ax;
            ay = -ay;
        }
        m.alliance = a;
        m.cell = c;
        m.x = x;
        m.y = y;
        m.aimX = ax;
        m.aimY = ay;
        return m;
    }

    /** This cell's spots copied to the other three cells, replacing whatever spots they had. */
    public static List<Spot> mirrorToAll(List<Spot> spots, Alliance a, FieldTargets.Cell c) {
        List<Spot> out = new ArrayList<>();
        for (Spot s : spots) if (s.alliance == a && s.cell == c) out.add(s);
        List<Spot> mine = new ArrayList<>(out);
        for (Alliance oa : Alliance.values()) {
            for (FieldTargets.Cell oc : FieldTargets.Cell.values()) {
                if (oa == a && oc == c) continue;
                for (Spot s : mine) out.add(moved(s, oa, oc));
            }
        }
        return out;
    }

    /** One point of the table. */
    public static final class Point {
        public Alliance alliance;
        public FieldTargets.Cell cell;
        public double x, y, rpm, hoodDeg, aimX, aimY;
        /** After the check: true if the physics says it scores. */
        public boolean scores;
    }

    /** The table: grid points in the shooting area within REACH_IN of a spot of their cell, blended. */
    public static List<Point> build(List<Spot> spots) {
        List<Point> out = new ArrayList<>();
        for (Alliance a : Alliance.values()) {
            for (FieldTargets.Cell c : FieldTargets.Cell.values()) {
                for (double x = -64; x <= 64; x += STEP_IN) {
                    for (double y = -64; y <= 64; y += STEP_IN) {
                        double[] k = ShotLab.clampRobot(a, c, x, y);
                        if (k[0] != x || k[1] != y) continue;
                        double[] b = blend(spots, a, c, x, y);
                        if (b == null) continue;
                        Point p = new Point();
                        p.alliance = a;
                        p.cell = c;
                        p.x = x;
                        p.y = y;
                        p.rpm = b[0];
                        p.hoodDeg = b[1];
                        p.aimX = b[2];
                        p.aimY = b[3];
                        out.add(p);
                    }
                }
            }
        }
        return out;
    }

    /** Shoots every point through the real physics (this grip and drag); returns the ones that miss, as words. */
    public static List<String> check(List<Point> table, double grip, double drag) {
        IntStream.range(0, table.size()).parallel().forEach(i -> {
            Point p = table.get(i);
            p.scores = ShotCalc.seats(new ShotCalc.Shot().pivot(p.x, p.y).target(p.alliance, p.cell).aim(p.aimX, p.aimY)
                    .rpm(p.rpm).hood(p.hoodDeg).grip(grip).drag(drag));
        });
        List<String> misses = new ArrayList<>();
        for (Point p : table) {
            if (!p.scores) misses.add(String.format(Locale.ROOT, "%s %s (%.0f, %.0f)", p.alliance, p.cell, p.x, p.y));
        }
        return misses;
    }

    /** The file for the robot (aim/ShotMap's format). */
    public static String export(List<Point> table, String comment) {
        StringBuilder b = new StringBuilder();
        b.append("# The Shot Lab's table for the robot (docs/SHOT_LAB.md), read by aim/ShotMap with V2Constants.SHOT_MAP_ENABLED.\n");
        b.append("# ").append(comment).append('\n');
        b.append("# SET FROM SIM: every point scored in the Lab's physics before this was written. NOT RUN ON THE ROBOT.\n");
        b.append("# point,alliance,cell,turret x in,turret y in,wheel rpm,hood deg from vertical,aim x in,aim y in\n");
        b.append(String.format(Locale.ROOT, "step_in,%.0f%n", STEP_IN));
        for (Point p : table) {
            b.append(String.format(Locale.ROOT, "point,%s,%s,%.0f,%.0f,%.0f,%.2f,%.2f,%.2f%n", p.alliance, p.cell, p.x, p.y, p.rpm, p.hoodDeg, p.aimX, p.aimY));
        }
        return b.toString();
    }
}
