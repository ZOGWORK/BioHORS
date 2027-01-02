package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.horizon36596.simloop.field.FieldWorld;
import org.horizon36596.simloop.field.GamePiece;
import org.horizon36596.simloop.field.GamePieceTracker;

/**
 * One V2 shot, answered once, for everything that asks: ShotTableTest, RobotVolleysTest and the Shot Lab window
 * (docs/SHOT_LAB.md). A real ball leaves the adjustable hood where the CAD says (ShotModel.adjustableExit) and flies
 * in SimLoop's game-piece physics into the real hinged hive (BiobuzzHive), walls, bounces and all.
 *
 * <p><b>Scored</b> always comes from that physics: the ball ends seated in the cell. It never comes from the spare
 * number below. The two can disagree (a ball that goes in off a wall has a negative spare and scores), so show both.
 *
 * <p><b>Inches to spare</b>, defined on BiobuzzHive's geometry with the cell on its 30 deg stop. The cell's opening
 * is its open outer face: in the hive's own frame (x along the axle, y along the bar, z up before the tilt) the
 * rectangle x in [-HALF_WIDTH_X_IN, +HALF_WIDTH_X_IN] by z in [0, CELL_HEIGHT_IN] at y = +-OUTER_FACE_Y_IN (north
 * +, south -), tilted with the bar 30 deg about the axle, so the opening faces outward and 30 deg up. Where the
 * ball's centre first crosses that plane, in flight, inward: the spare is the centre's distance to the rectangle's
 * nearest edge, less the ball's radius. Positive: that much room between the ball's edge and the rim. Negative:
 * the ball touches the rim (or, past minus the radius, crosses outside the opening). NaN: it never reached the
 * opening's plane before landing (short). The crossing is taken on the ball's FREE path (the same launch and the same
 * drag law, with nothing to hit), because a ball that clips the rim has bounced before its centre gets there: the
 * spare says how close it came, the physics what happened next. In free flight the two paths agree to a few
 * hundredths of an inch (ShotCalcTest).
 *
 * <p>Field frame (aim/FieldTargets): inches, +X toward the audience's right, +Y away from the audience. Hood angles
 * are degrees back from VERTICAL: 21 means the ball leaves 69 deg above the floor.
 */
public final class ShotCalc {

    /** Pollen radius, inches. SPEC (the field file; the manual says about 2.8 in across). */
    public static final double BALL_RADIUS_IN = BiobuzzHiveTest.R;
    /** SimLoop's default gravity, in/s^2 (GamePiecePhysicsConfig: standard gravity). SPEC. */
    public static final double GRAVITY_IN_PER_S2 = 386.09;
    /** The physics steps in these ticks; the old seats() did, and calibrations were found at it. */
    static final double TICK_S = 0.02;
    /** A shot is followed this long: long enough to seat, or to bounce out. */
    static final double FOLLOW_S = 2.4;

    private ShotCalc() {
    }

    /** What to shoot. Plain fields with defaults; set what differs. */
    public static final class Shot {
        /** Turret pivot, field inches. */
        public double pivotX, pivotY;
        public Alliance alliance = Alliance.RED;
        public FieldTargets.Cell cell = FieldTargets.Cell.SOUTH;
        /** Where the turret points, field inches (the cell's middle, or FieldTargets.shotAimPoint, or anywhere). */
        public double aimX = Double.NaN, aimY = Double.NaN;
        /** Extra turn on top of pointing at the aim point, degrees CCW: a deliberate aim error. */
        public double yawErrDeg;
        /** Degrees back from vertical. */
        public double hoodDeg = 21.0;
        /** Flywheel speed, rpm. */
        public double rpm = 3250.0;
        /** Fraction of the wheel's rim speed the ball leaves with, times 2 (ShotModel.V2_GRIP_EFFICIENCY's meaning). */
        public double grip = ShotModel.V2_GRIP_EFFICIENCY;
        /** SimLoop's quadratic air drag, per inch. 0: a vacuum, as every calibrated number was found. */
        public double dragPerInch;
        /** The robot's own velocity, field in/s, added to the ball's. */
        public double robotVx, robotVy;

        public Shot pivot(double x, double y) {
            pivotX = x;
            pivotY = y;
            return this;
        }

        public Shot target(Alliance a, FieldTargets.Cell c) {
            alliance = a;
            cell = c;
            return this;
        }

        /** Aim at the cell's middle. */
        public Shot aimAtMiddle() {
            double[] m = FieldTargets.cellAimPoint(alliance, cell);
            return aim(m[0], m[1]);
        }

        public Shot aim(double x, double y) {
            aimX = x;
            aimY = y;
            return this;
        }

        public Shot hood(double deg) {
            hoodDeg = deg;
            return this;
        }

        public Shot rpm(double r) {
            rpm = r;
            return this;
        }

        public Shot grip(double g) {
            grip = g;
            return this;
        }

        public Shot drag(double k) {
            dragPerInch = k;
            return this;
        }

        public Shot yawErr(double deg) {
            yawErrDeg = deg;
            return this;
        }

        public Shot robotVelocity(double vx, double vy) {
            robotVx = vx;
            robotVy = vy;
            return this;
        }

        public Shot copy() {
            Shot s = new Shot();
            s.pivotX = pivotX;
            s.pivotY = pivotY;
            s.alliance = alliance;
            s.cell = cell;
            s.aimX = aimX;
            s.aimY = aimY;
            s.yawErrDeg = yawErrDeg;
            s.hoodDeg = hoodDeg;
            s.rpm = rpm;
            s.grip = grip;
            s.dragPerInch = dragPerInch;
            s.robotVx = robotVx;
            s.robotVy = robotVy;
            return s;
        }

        /** Pivot to the cell's middle, inches: the distance the robot's table is looked up by. */
        public double distanceIn() {
            double[] m = FieldTargets.cellAimPoint(alliance, cell);
            return Math.hypot(m[0] - pivotX, m[1] - pivotY);
        }

        /** The direction the ball leaves in, field radians CCW from +X. */
        public double yawRad() {
            double ax = aimX, ay = aimY;
            if (Double.isNaN(ax) || Double.isNaN(ay)) {
                double[] m = FieldTargets.cellAimPoint(alliance, cell);
                ax = m[0];
                ay = m[1];
            }
            return Math.atan2(ay - pivotY, ax - pivotX) + Math.toRadians(yawErrDeg);
        }
    }

    /** What happened. */
    public static final class Result {
        /** The ball ended seated in the cell (the physics says so). */
        public boolean scored;
        /** The ball's centre each tick from launch, field inches: x0, y0, z0, x1, ... */
        public double[] flight;
        /** Degrees above the floor, and in/s, as it leaves (the robot's motion included). */
        public double launchAngleDeg, launchSpeedInPerS;
        /** Time from launch to the opening's plane, s; NaN if it never got there. */
        public double flightTimeS = Double.NaN;
        /** Degrees below level the ball is moving at the opening (positive: coming down). NaN if it never got there. */
        public double entryAngleDeg = Double.NaN;
        /** Where the centre crossed the opening, in the opening's own axes, inches: across (field +X for either cell)
         *  and up from the middle of its height. NaN if it never got there. */
        public double crossAcrossIn = Double.NaN, crossUpIn = Double.NaN;
        /** Inches to spare (see the class comment). NaN if it never got there. */
        public double spareIn = Double.NaN;

        public boolean reachedOpening() {
            return !Double.isNaN(spareIn);
        }

        /** In plain words, for a screen: "IN, 1.7 in to spare", "OUT: hits the rim", "OUT: short". */
        public String words() {
            String room = !reachedOpening() ? "never reaches the opening"
                    : spareIn >= 0 ? String.format(java.util.Locale.ROOT, "%.1f in to spare", spareIn)
                    : spareIn > -2 * BALL_RADIUS_IN ? "touches the rim" : where();
            return (scored ? "IN, " : "OUT, ") + room;
        }

        private String where() {
            double h = BiobuzzHive.CELL_HEIGHT_IN / 2, w = BiobuzzHive.HALF_WIDTH_X_IN;
            if (crossUpIn > h) return "over the top";
            if (crossUpIn < -h) return "under the lip";
            return Math.abs(crossAcrossIn) > w ? "wide" : "outside the opening";
        }
    }

    /** The hive on its stop, this alliance's, in a tracker with this much drag (and nothing else on the field). */
    static GamePieceTracker tracker(Alliance alliance, FieldTargets.Cell cell, double dragPerInch) {
        boolean red = alliance == Alliance.RED;
        GamePieceTracker t = new GamePieceTracker(1, FieldWorld.builder().perimeter(72, 72)
                .physics(BiobuzzPhysicsWorld.physics(dragPerInch)).kinematicBody(BiobuzzHive.body(red)).build());
        t.setBodyMotion(BiobuzzHive.bodyName(red), BiobuzzHive.angleWithUp(cell == FieldTargets.Cell.NORTH), 0.0);
        return t;
    }

    /** The launch, {x, y, z, vx, vy, vz}: ShotModel's, the same arithmetic the old ShotTableTest.seats used. */
    static double[] launch(Shot s) {
        double[] e = ShotModel.adjustableExit(s.hoodDeg);
        // v2ExitSpeed(rpm) / exitSpeed(1) is the rpm that gives that speed through ShotModel.launch; the grip ratio is
        // exactly 1.0 at the default, so the default shot is bit for bit the old one.
        double asRpm = ShotModel.v2ExitSpeed(s.rpm) * (s.grip / ShotModel.V2_GRIP_EFFICIENCY) / ShotModel.exitSpeed(1.0);
        return ShotModel.launch(s.pivotX, s.pivotY, s.yawRad(), asRpm, e[0], 0.0, e[1], 90.0 - s.hoodDeg, s.robotVx, s.robotVy);
    }

    /** The real physics: about 2.4 s of sim, a few ms of CPU. */
    public static Result shoot(Shot s) {
        boolean red = s.alliance == Alliance.RED, north = s.cell == FieldTargets.Cell.NORTH;
        GamePieceTracker tracker = tracker(s.alliance, s.cell, s.dragPerInch);
        double[] l = launch(s);
        Result r = new Result();
        fillLaunch(r, l);
        int id = tracker.addHeldPiece("pollen", BALL_RADIUS_IN);
        tracker.launch(id, "shot", l[0], l[1], l[2], l[3], l[4], l[5]);
        int n = (int) Math.ceil(FOLLOW_S / TICK_S) + 1;
        double[] flight = new double[3 * n];
        flight[0] = l[0];
        flight[1] = l[1];
        flight[2] = l[2];
        int k = 1;
        for (double t = 0; t < FOLLOW_S; t += TICK_S) {
            tracker.advance(TICK_S);
            GamePiece p = tracker.getPiece(id);
            if (k < n) {
                flight[3 * k] = p.getFieldXInches();
                flight[3 * k + 1] = p.getFieldYInches();
                flight[3 * k + 2] = p.getFieldZInches();
                k++;
            }
        }
        ShotCalc.Result free = quickArc(s);
        r.flightTimeS = free.flightTimeS;
        r.entryAngleDeg = free.entryAngleDeg;
        r.crossAcrossIn = free.crossAcrossIn;
        r.crossUpIn = free.crossUpIn;
        r.spareIn = free.spareIn;
        r.flight = java.util.Arrays.copyOf(flight, 3 * k);
        r.scored = BiobuzzHive.cellName(red, north).equals(tracker.getPiece(id).getSeatedCellName());
        return r;
    }

    /** True if one ball seats: shoot(s).scored. */
    public static boolean seats(Shot s) {
        return shoot(s).scored;
    }

    /**
     * The free path, with no collisions: the same launch and SimLoop's drag law (a = -k |v| v, gravity down),
     * integrated here in small steps. Under a millisecond: the window draws it while something is being dragged, and
     * shoot() takes the opening crossing from it. Nothing to hit, so {@code scored} is left false.
     */
    public static Result quickArc(Shot s) {
        boolean red = s.alliance == Alliance.RED, north = s.cell == FieldTargets.Cell.NORTH;
        double[] l = launch(s);
        Result r = new Result();
        fillLaunch(r, l);
        double dt = 0.002, k = s.dragPerInch;
        double[] st = l.clone();
        int every = (int) Math.round(TICK_S / dt);
        java.util.List<double[]> pts = new java.util.ArrayList<>();
        pts.add(new double[] {st[0], st[1], st[2]});
        boolean looking = true;
        for (int i = 1; i <= (int) (1.6 / dt); i++) {
            double[] prev = st.clone();
            rk4(st, dt, k);
            if (i % every == 0) pts.add(new double[] {st[0], st[1], st[2]});
            if (looking && crossing(r, prev, st, (i - 1) * dt, dt, red, north)) looking = false;
            if (st[2] <= BALL_RADIUS_IN) {
                pts.add(new double[] {st[0], st[1], st[2]});
                break;
            }
        }
        r.flight = new double[3 * pts.size()];
        for (int i = 0; i < pts.size(); i++) System.arraycopy(pts.get(i), 0, r.flight, 3 * i, 3);
        return r;
    }

    private static void rk4(double[] s, double dt, double k) {
        double[] a = deriv(s, k), b = deriv(add(s, a, dt / 2), k), c = deriv(add(s, b, dt / 2), k), d = deriv(add(s, c, dt), k);
        for (int i = 0; i < 6; i++) s[i] += dt / 6 * (a[i] + 2 * b[i] + 2 * c[i] + d[i]);
    }

    private static double[] add(double[] s, double[] d, double h) {
        double[] o = new double[6];
        for (int i = 0; i < 6; i++) o[i] = s[i] + h * d[i];
        return o;
    }

    private static double[] deriv(double[] s, double k) {
        double v = Math.sqrt(s[3] * s[3] + s[4] * s[4] + s[5] * s[5]);
        return new double[] {s[3], s[4], s[5], -k * v * s[3], -k * v * s[4], -GRAVITY_IN_PER_S2 - k * v * s[5]};
    }

    private static void fillLaunch(Result r, double[] l) {
        double horiz = Math.hypot(l[3], l[4]);
        r.launchSpeedInPerS = Math.sqrt(horiz * horiz + l[5] * l[5]);
        r.launchAngleDeg = Math.toDegrees(Math.atan2(l[5], horiz));
    }

    /** {across, along-outward past the face, up from the lip} of a field point, in the up cell's opening frame. */
    static double[] toOpening(boolean red, boolean north, double x, double y, double z) {
        double px = red ? -FieldTargets.HIVE_PIVOT_X_IN : FieldTargets.HIVE_PIVOT_X_IN;
        double th = BiobuzzHive.angleWithUp(north);
        double dx = x - px, dy = y, dz = z - BiobuzzHive.AXLE_Z_IN;
        // The body turns +th about +X: local = Rx(-th) (field - pivot).
        double ly = dy * Math.cos(th) + dz * Math.sin(th), lz = -dy * Math.sin(th) + dz * Math.cos(th);
        double out = (north ? ly : -ly) - BiobuzzHive.OUTER_FACE_Y_IN;
        return new double[] {dx, out, lz};
    }

    /** If the centre went from outside the opening's plane to inside between a and b, fills the crossing and says so. */
    private static boolean crossing(Result r, double[] a, double[] b, double t0, double dt, boolean red, boolean north) {
        double[] oa = toOpening(red, north, a[0], a[1], a[2]), ob = toOpening(red, north, b[0], b[1], b[2]);
        if (!(oa[1] > 0 && ob[1] <= 0)) return false;
        // Cubic Hermite on position and velocity, then bisect the plane distance: the arc bends over a tick.
        double lo = 0, hi = 1;
        double[] p = null;
        for (int i = 0; i < 40; i++) {
            double m = (lo + hi) / 2;
            p = hermite(a, b, dt, m);
            if (toOpening(red, north, p[0], p[1], p[2])[1] > 0) lo = m;
            else hi = m;
        }
        double f = (lo + hi) / 2;
        p = hermite(a, b, dt, f);
        double[] o = toOpening(red, north, p[0], p[1], p[2]);
        double vz = a[5] + f * (b[5] - a[5]), vh = Math.hypot(a[3] + f * (b[3] - a[3]), a[4] + f * (b[4] - a[4]));
        r.flightTimeS = t0 + f * dt;
        r.entryAngleDeg = Math.toDegrees(Math.atan2(-vz, vh));
        r.crossAcrossIn = o[0];
        double halfH = BiobuzzHive.CELL_HEIGHT_IN / 2;
        r.crossUpIn = o[2] - halfH;
        r.spareIn = spare(o[0], o[2] - halfH);
        return true;
    }

    /** Signed room between a ball centred at (across, up-from-middle) and the opening's outline, less the radius. */
    static double spare(double across, double up) {
        double w = BiobuzzHive.HALF_WIDTH_X_IN, h = BiobuzzHive.CELL_HEIGHT_IN / 2;
        double ex = Math.abs(across) - w, ey = Math.abs(up) - h;
        double inside = Math.min(-ex, -ey);
        double gap = ex <= 0 && ey <= 0 ? inside : -Math.hypot(Math.max(ex, 0), Math.max(ey, 0));
        return gap - BALL_RADIUS_IN;
    }

    private static double[] hermite(double[] a, double[] b, double dt, double f) {
        double h00 = 2 * f * f * f - 3 * f * f + 1, h10 = f * f * f - 2 * f * f + f, h01 = -2 * f * f * f + 3 * f * f, h11 = f * f * f - f * f;
        double[] o = new double[3];
        for (int i = 0; i < 3; i++) o[i] = h00 * a[i] + h10 * dt * a[i + 3] + h01 * b[i] + h11 * dt * b[i + 3];
        return o;
    }
}
