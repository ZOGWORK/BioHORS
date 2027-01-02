package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.ShotTable;
import org.firstinspires.ftc.teamcode.auto.V2ShootingZone;
import org.firstinspires.ftc.teamcode.sim.desktop.ShotLabView;
import org.firstinspires.ftc.teamcode.sim.desktop.ShotLabWindow;
import org.firstinspires.ftc.teamcode.sim.desktop.ShotLabWindow.Control;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.function.Consumer;
import java.util.stream.IntStream;

/**
 * The Shot Lab's controller (docs/SHOT_LAB.md): what the window shows and what its mouse and buttons do. No AWT
 * here, so the tests drive it without a display. Every answer comes from ShotCalc; while something is being dragged
 * the window shows ShotCalc's quick free path, and the real physics runs on a background thread once it is let go.
 * Each change bumps a counter; an answer computed for an older counter is dropped.
 *
 * <p>Wheel speeds here are the REAL robot's rpm: the default grip, ROBOT_GRIP, makes this sim's scoring speeds the
 * robot's (CALIBRATED FROM ROBOT, 2026-12-31). So the table's own numbers (which include RPM_SCALE) compare directly.
 */
public class ShotLab implements ShotLabWindow.Backend {

    /** The grip that matches today's robot. CALIBRATED FROM ROBOT (2026-12-31, RobotVolleysTest): the robot's 3150 rpm
     *  at 52 in is this sim's 3190, the middle of its scoring speeds there with the hood at 21 deg; the fixed-hood table
     *  says the same (its 52 in row, 3250 x RPM_SCALE, is ShotTableTest's 3190). So real rpm x 3190 / (3250 x RPM_SCALE)
     *  is this sim's rpm at V2_GRIP_EFFICIENCY. */
    public static final double ROBOT_GRIP = ShotModel.V2_GRIP_EFFICIENCY * 3190.0 / (3250.0 * ShotTable.RPM_SCALE);
    /** The robot's centre stays this far inside the field's centre lines: 70.7 in to the wall less about half the
     *  frame's length. APPROX (the same 62.5 ShotTableTest uses). */
    public static final double FIELD_LIMIT_IN = 62.5;
    /** The hood the code assumes while it does not move, degrees from vertical: NEEDS MEASUREMENT (AGENTS.md). */
    public static final double FIXED_HOOD_DEG = 21.0;
    /** Room for error, the steps tried: speed in 20 rpm steps up to 400 each way, aim in 0.5 deg steps up to 6. */
    static final int RPM_STEP = 20, RPM_STEPS = 20;
    static final double AIM_STEP_DEG = 0.5;
    static final int AIM_STEPS = 12;
    /** The heat map's test: still in with the speed this far off, or the aim this far off. SET BY HAND. */
    static final double HEAT_RPM = 60, HEAT_AIM_DEG = 1.5;
    static final double HEAT_STEP_IN = 4;

    // ---- the state (guarded by this) ----
    Alliance alliance = Alliance.RED;
    FieldTargets.Cell cell = FieldTargets.Cell.SOUTH;
    double robotX = -12.75, robotY = -61.3, headingRad = Math.PI / 2;
    boolean manual = true, movingHood;
    double hoodDeg = FIXED_HOOD_DEG, rpm = 3150, grip = ROBOT_GRIP, drag = 0.0;
    double aimX, aimY;
    /** Bumped by every change of the shot; answers for another value are dropped. */
    long gen;
    /** Bumped by every change the heat map depends on. */
    long heatGen;
    ShotCalc.Result shown;
    boolean shownIsPhysics;
    String room = "";
    List<String> todayLines = new ArrayList<>();
    String status = "Ready.";
    double[] heatX = new double[0], heatY = new double[0];
    int[] heatLevel = new int[0];
    /** Milliseconds from letting go to the physics answer, last time. */
    double lastPhysicsMs = Double.NaN, lastRoomMs = Double.NaN;
    /** The last room-for-error answer shown. */
    Answer lastRoom;
    private long submittedAtNs;

    /** The real volleys and test shots (docs/data/robot-volleys.csv), and the last fit. */
    java.nio.file.Path csv = new java.io.File(PhysicsTipDemoTest.projectRoot(), "docs/data/robot-volleys.csv").toPath();
    List<ShotFit.Volley> volleys = new ArrayList<>();
    ShotFit.Fit fit;
    /** The saved spots (docs/data/shot-spots.csv), the one picked, and the robot's table built from them. */
    java.nio.file.Path spotsFile = new java.io.File(PhysicsTipDemoTest.projectRoot(), "docs/data/shot-spots.csv").toPath();
    java.nio.file.Path exportFile = new java.io.File(PhysicsTipDemoTest.projectRoot(), "TeamCode/src/main/assets/shot-map.csv").toPath();
    List<ShotSpots.Spot> spots = new ArrayList<>();
    ShotSpots.Spot picked;
    boolean follow;
    /** Bumped by every change to the spots; a table is good for export only if built from the current ones. */
    long spotsVersion;
    List<ShotSpots.Point> table;
    List<String> tableMisses = new ArrayList<>();
    long tableVersion = -1;
    double tableGrip = Double.NaN, tableDrag = Double.NaN;
    String tableWords = "";
    /** The Test shots fields as typed. */
    final java.util.Map<String, String> typed = new java.util.HashMap<>();

    private final List<Runnable> listeners = new CopyOnWriteArrayList<>();
    private final ExecutorService physics = Executors.newSingleThreadExecutor(daemon("shotlab-physics"));
    private final ExecutorService heat = Executors.newSingleThreadExecutor(daemon("shotlab-heat"));
    private final ExecutorService search = Executors.newSingleThreadExecutor(daemon("shotlab-search"));
    /** False in tests that want to step the background work by hand. */
    boolean background = true;
    final java.util.concurrent.atomic.AtomicInteger busy = new java.util.concurrent.atomic.AtomicInteger();

    public ShotLab() {
        double[] a = FieldTargets.shotAimPoint(alliance, cell);
        aimX = a[0];
        aimY = a[1];
        aimRobot();
        loadVolleys();
        loadSpots();
    }

    /** Reads the saved spots again; a missing file is no spots, a broken one says so. */
    synchronized void loadSpots() {
        try {
            spots = ShotSpots.read(spotsFile);
        } catch (Exception e) {
            spots = new ArrayList<>();
            status = "Could not read " + spotsFile.getFileName() + ": " + e.getMessage();
        }
        picked = null;
        spotsVersion++;
    }

    /** With "follow the blended aim" on: the aim point, speed and hood from the saved spots round the robot. */
    private synchronized void followBlend() {
        if (!follow) return;
        double[] p = pivot();
        double[] b = ShotSpots.blend(spots, alliance, cell, p[0], p[1]);
        if (b == null) return;
        rpm = Math.round(b[0]);
        hoodDeg = b[1];
        aimX = b[2];
        aimY = b[3];
        aimRobot();
    }

    /** Reads the CSV again; a missing or broken file leaves no volleys and says so. */
    synchronized void loadVolleys() {
        try {
            volleys = ShotFit.read(csv);
        } catch (Exception e) {
            volleys = new ArrayList<>();
            status = "Could not read " + csv.getFileName() + ": " + e.getMessage();
        }
    }

    private static java.util.concurrent.ThreadFactory daemon(String name) {
        return r -> {
            Thread t = new Thread(r, name);
            t.setDaemon(true);
            return t;
        };
    }

    /** Starts the first answers. */
    public void start() {
        submitPhysics();
        submitHeat();
    }

    public boolean idle() {
        return busy.get() == 0;
    }

    // ---- geometry ----

    synchronized double[] pivot() {
        double o = V2Constants.TURRET_X_OFFSET_IN;
        return new double[] {robotX + Math.cos(headingRad) * o, robotY + Math.sin(headingRad) * o};
    }

    /** In MANUAL the whole robot turns to the aim point (the pivot moves with it, so twice). */
    private synchronized void aimRobot() {
        if (!manual) return;
        for (int i = 0; i < 3; i++) {
            double[] p = pivot();
            headingRad = Math.atan2(aimY - p[1], aimX - p[0]);
        }
    }

    /**
     * Where the robot's centre may be while shooting at this cell: on the field, on its alliance's half and outboard
     * of the cell's outer face, as V2ShootingZone draws those lines (its 40 to 58 in range is the auto's choice, not a
     * rule, so the Lab lets the robot go further).
     */
    public static double[] clampRobot(Alliance a, FieldTargets.Cell c, double x, double y) {
        double face = V2ShootingZone.CELL_OUTER_FACE_IN + V2ShootingZone.MARGIN_IN, half = V2ShootingZone.MARGIN_IN;
        x = Math.max(-FIELD_LIMIT_IN, Math.min(FIELD_LIMIT_IN, x));
        y = Math.max(-FIELD_LIMIT_IN, Math.min(FIELD_LIMIT_IN, y));
        x = a == Alliance.RED ? Math.min(x, -half) : Math.max(x, half);
        y = c == FieldTargets.Cell.SOUTH ? Math.min(y, -face) : Math.max(y, face);
        return new double[] {x, y};
    }

    /** The aim point stays on the cell: within its half width across and from 6 in behind its middle to 6 in past
     *  its outer face. */
    public static double[] clampAim(Alliance a, FieldTargets.Cell c, double x, double y) {
        double[] m = FieldTargets.cellAimPoint(a, c);
        double out = c == FieldTargets.Cell.NORTH ? 1 : -1;
        double along = (y - m[1]) * out;
        along = Math.max(-6, Math.min(FieldTargets.CELL_CENTRE_FROM_PIVOT_IN + 6, along));
        x = Math.max(m[0] - BiobuzzHive.HALF_WIDTH_X_IN, Math.min(m[0] + BiobuzzHive.HALF_WIDTH_X_IN, x));
        return new double[] {x, m[1] + along * out};
    }

    synchronized ShotCalc.Shot shot() {
        double[] p = pivot();
        return new ShotCalc.Shot().pivot(p[0], p[1]).target(alliance, cell).aim(aimX, aimY).hood(hoodDeg).rpm(rpm)
                .grip(grip).drag(drag);
    }

    /**
     * Today's Comp TeleOp from here: its aim point and its speed and hood (V2TeleOp, 455ea3a). In turret mode the speed
     * follows the distance by ShotTable.rpmAt; in MANUAL it is the table's default distance (52 in, 3150 rpm). The
     * hood does not move today, so it is this Lab's fixed hood; in Moving mode, the table's hood.
     */
    synchronized ShotCalc.Shot todayShot() {
        return today(shot(), manual, movingHood);
    }

    static ShotCalc.Shot today(ShotCalc.Shot from, boolean manual, boolean moving) {
        ShotCalc.Shot s = from.copy();
        double[] a = FieldTargets.shotAimPoint(s.alliance, s.cell);
        double d = manual ? Double.NaN : s.distanceIn();
        s.aim(a[0], a[1]).rpm(ShotTable.rpmAt(d));
        if (moving) s.hood(ShotTable.hoodDegAt(d));
        return s;
    }

    // ---- the Backend ----

    @Override
    public synchronized void dragRobot(double x, double y) {
        double[] c = clampRobot(alliance, cell, x, y);
        robotX = c[0];
        robotY = c[1];
        aimRobot();
        followBlend();
        quick();
    }

    @Override
    public synchronized void dragAim(double x, double y) {
        double[] c = clampAim(alliance, cell, x, y);
        aimX = c[0];
        aimY = c[1];
        aimRobot();
        quick();
    }

    @Override
    public void dragEnded() {
        submitPhysics();
    }

    /** A changed shot: the quick path now, the physics answer later; older answers are dropped. */
    private synchronized void quick() {
        gen++;
        shown = ShotCalc.quickArc(shot());
        shownIsPhysics = false;
        room = "working it out...";
        changed();
    }

    @Override
    public void edit(String key, String value) {
        boolean heatToo = false;
        if (key.startsWith("ts")) {
            synchronized (this) {
                typed.put(key, value.trim());
            }
            return;
        }
        synchronized (this) {
            try {
                switch (key) {
                    case "alliance": {
                        Alliance a = value.startsWith("BLUE") ? Alliance.BLUE : Alliance.RED;
                        if (a != alliance) mirrorAlliance();
                        heatToo = true;
                        break;
                    }
                    case "cell": {
                        FieldTargets.Cell c = value.startsWith("North") ? FieldTargets.Cell.NORTH : FieldTargets.Cell.SOUTH;
                        if (c != cell) mirrorCell();
                        heatToo = true;
                        break;
                    }
                    case "follow":
                        follow = Boolean.parseBoolean(value);
                        followBlend();
                        break;
                    case "manual":
                        manual = Boolean.parseBoolean(value);
                        aimRobot();
                        heatToo = true;
                        break;
                    case "hood":
                        movingHood = value.startsWith("Moving");
                        if (!movingHood) hoodDeg = FIXED_HOOD_DEG;
                        heatToo = true;
                        break;
                    default:
                        double v = Double.parseDouble(value.trim());
                        if (Double.isNaN(v) || Double.isInfinite(v)) break;
                        heatToo = set(key, v);
                }
            } catch (NumberFormatException e) {
                status = "\"" + value + "\" is not a number.";
                changed();
                return;
            }
            quick();
        }
        submitPhysics();
        if (heatToo) submitHeat();
    }

    /** A typed number; true if the heat map depends on it. */
    synchronized boolean set(String key, double v) {
        switch (key) {
            case "robotX":
            case "robotY": {
                double[] c = clampRobot(alliance, cell, key.equals("robotX") ? v : robotX, key.equals("robotY") ? v : robotY);
                robotX = c[0];
                robotY = c[1];
                aimRobot();
                return false;
            }
            case "headingDeg":
                if (!manual) headingRad = Math.toRadians(v);
                return false;
            case "aimX":
            case "aimY": {
                double[] c = clampAim(alliance, cell, key.equals("aimX") ? v : aimX, key.equals("aimY") ? v : aimY);
                aimX = c[0];
                aimY = c[1];
                aimRobot();
                return false;
            }
            case "hoodDeg":
                hoodDeg = Math.max(V2Constants.HOOD_STEEP_DEG, Math.min(V2Constants.HOOD_FLAT_DEG, v));
                return !movingHood;
            case "rpm":
                rpm = Math.max(1000, Math.min(6000, v));
                return false;
            case "grip":
                grip = Math.max(0.2, Math.min(0.7, v));
                return true;
            case "drag":
                drag = Math.max(0, Math.min(0.01, v));
                return true;
            default:
                return false;
        }
    }

    /** The same shot for the other alliance: turned half a turn about the field's centre. */
    synchronized void mirrorAlliance() {
        alliance = alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
        cell = cell.other();
        robotX = -robotX;
        robotY = -robotY;
        headingRad += Math.PI;
        aimX = -aimX;
        aimY = -aimY;
        heatGen++;
    }

    /** The same shot into the alliance's other cell: reflected across the field's width line (y to -y). */
    synchronized void mirrorCell() {
        cell = cell.other();
        robotY = -robotY;
        headingRad = -headingRad;
        aimY = -aimY;
        heatGen++;
    }

    @Override
    public void command(String key) {
        switch (key) {
            case "todayAim":
                synchronized (this) {
                    double[] a = FieldTargets.shotAimPoint(alliance, cell);
                    aimX = a[0];
                    aimY = a[1];
                    aimRobot();
                    quick();
                }
                submitPhysics();
                break;
            case "todaySpeed":
                synchronized (this) {
                    ShotCalc.Shot t = todayShot();
                    rpm = t.rpm;
                    hoodDeg = t.hoodDeg;
                    quick();
                }
                submitPhysics();
                break;
            case "mirrorAlliance":
            case "mirrorCell":
                synchronized (this) {
                    if (key.equals("mirrorAlliance")) mirrorAlliance();
                    else mirrorCell();
                    quick();
                }
                submitPhysics();
                submitHeat();
                break;
            case "bestShot":
                runSearch("Finding the best speed" + (movingHood ? " and hood" : "") + "...", this::bestShot);
                break;
            case "bestAim":
                runSearch("Finding the aim point with the most room...", this::bestAim);
                break;
            case "saveTestShot":
                saveTestShot();
                break;
            case "fit":
                runSearch("Fitting grip and drag to the test shots...", g -> runFit());
                break;
            case "useFit":
                synchronized (this) {
                    if (fit == null || Double.isNaN(fit.grip)) {
                        status = "Press Fit first.";
                        changed();
                        return;
                    }
                    grip = fit.grip;
                    drag = fit.drag;
                    quick();
                }
                submitPhysics();
                submitHeat();
                break;
            case "addSpot":
            case "updateSpot":
            case "deleteSpot":
            case "mirrorSpots":
                synchronized (this) {
                    editSpots(key);
                    changed();
                }
                break;
            case "saveSpots":
                saveSpots();
                break;
            case "loadSpots":
                synchronized (this) {
                    loadSpots();
                    status = spots.size() + " spots read from " + spotsFile.getFileName() + ".";
                    changed();
                }
                break;
            case "buildTable":
                runSearch("Building the robot's table and shooting every point...", g -> buildTable());
                break;
            case "exportTable":
                runSearch("Checking the table before writing it...", g -> exportTable());
                break;
            default:
                extraCommand(key);
        }
    }

    /** For the phases that add buttons. */
    protected void extraCommand(String key) {
    }

    /** A click on a real volley: the robot goes to its spot with its wheel speed, to see what the sim says. */
    @Override
    public void clickMark(int index) {
        synchronized (this) {
            if (index < 0) return;
            List<int[]> groups = volleyGroups();
            if (index >= groups.size()) {
                clickOtherMark(index - groups.size());
                return;
            }
            ShotFit.Volley v = volleys.get(groups.get(index)[0]);
            double[] p = viewPoint(v.pivot(), v.cell());
            robotX = p[0];
            robotY = p[1];
            rpm = v.wheelRpm;
            aimRobot();
            quick();
            status = String.format(Locale.ROOT, "A real volley: %d of %d in, %d long, %d short, at %.0f rpm from %.0f in (the first from this spot).",
                    v.made, v.balls, v.longs, v.shortCount(), v.wheelRpm, v.distanceIn);
        }
        submitPhysics();
    }

    /** Volleys from the same spot (to the inch), as lists of their indexes, in the CSV's order: one mark each. */
    synchronized List<int[]> volleyGroups() {
        java.util.LinkedHashMap<String, List<Integer>> g = new java.util.LinkedHashMap<>();
        for (int i = 0; i < volleys.size(); i++) {
            double[] p = volleys.get(i).pivot();
            g.computeIfAbsent(String.format(Locale.ROOT, "%.0f,%.0f", p[0], p[1]), k -> new ArrayList<>()).add(i);
        }
        List<int[]> out = new ArrayList<>();
        for (List<Integer> l : g.values()) out.add(l.stream().mapToInt(Integer::intValue).toArray());
        return out;
    }

    /** A click on a saved spot (marks after the volleys): pick it and show its shot. */
    protected void clickOtherMark(int index) {
        List<ShotSpots.Spot> here = spotsHere();
        if (index < 0 || index >= here.size()) return;
        synchronized (this) {
            picked = here.get(index);
            robotX = picked.x;
            robotY = picked.y;
            aimX = picked.aimX;
            aimY = picked.aimY;
            rpm = picked.rpm;
            hoodDeg = picked.hoodDeg;
            aimRobot();
            quick();
            status = "Picked spot " + picked.name + ". Change it, then Update this spot.";
        }
        submitPhysics();
    }

    /** The spots of the alliance and cell on screen, in file order. */
    synchronized List<ShotSpots.Spot> spotsHere() {
        List<ShotSpots.Spot> out = new ArrayList<>();
        for (ShotSpots.Spot sp : spots) if (sp.alliance == alliance && sp.cell == cell) out.add(sp);
        return out;
    }

    private synchronized void editSpots(String key) {
        double[] p = pivot();
        switch (key) {
            case "addSpot": {
                ShotSpots.Spot sp = new ShotSpots.Spot();
                fillSpot(sp, p);
                java.util.Set<String> used = new java.util.HashSet<>();
                for (ShotSpots.Spot o : spotsHere()) used.add(o.name);
                int n = 1;
                while (used.contains("S" + n)) n++;
                sp.name = "S" + n;
                spots.add(sp);
                picked = sp;
                status = "Added spot " + sp.name + ".";
                break;
            }
            case "updateSpot":
                if (picked == null) {
                    status = "Click a spot (a blue square) first.";
                    return;
                }
                fillSpot(picked, p);
                status = "Updated spot " + picked.name + ".";
                break;
            case "deleteSpot":
                if (picked == null) {
                    status = "Click a spot (a blue square) first.";
                    return;
                }
                spots.remove(picked);
                status = "Deleted spot " + picked.name + ".";
                picked = null;
                break;
            default:
                spots = ShotSpots.mirrorToAll(spots, alliance, cell);
                picked = null;
                status = String.format(Locale.ROOT, "This cell's %d spots copied to the other three cells (their old spots replaced).", spotsHere().size());
        }
        spotsVersion++;
    }

    private void fillSpot(ShotSpots.Spot sp, double[] p) {
        sp.alliance = alliance;
        sp.cell = cell;
        sp.x = Math.round(p[0] * 10) / 10.0;
        sp.y = Math.round(p[1] * 10) / 10.0;
        sp.aimX = aimX;
        sp.aimY = aimY;
        sp.rpm = rpm;
        sp.hoodDeg = hoodDeg;
    }

    void saveSpots() {
        List<ShotSpots.Spot> copy;
        String comment;
        synchronized (this) {
            copy = new ArrayList<>(spots);
            comment = String.format(Locale.ROOT, "Speeds are the real robot's rpm at grip %.4f, drag %.4f; hood %s. SET FROM SIM.", grip, drag,
                    movingHood ? "moving" : String.format(Locale.ROOT, "fixed at %.1f deg (NEEDS MEASUREMENT)", hoodDeg));
        }
        try {
            ShotSpots.write(spotsFile, copy, comment);
            synchronized (this) {
                status = copy.size() + " spots saved to " + spotsFile.getFileName() + ".";
                changed();
            }
        } catch (Exception e) {
            synchronized (this) {
                status = "Could not save the spots: " + e.getMessage();
                changed();
            }
        }
    }

    /** Builds the table from the spots and shoots every point; records what missed. */
    void buildTable() {
        List<ShotSpots.Spot> copy;
        double gr, dr;
        long version;
        synchronized (this) {
            copy = new ArrayList<>();
            for (ShotSpots.Spot sp : spots) copy.add(sp.copy());
            gr = grip;
            dr = drag;
            version = spotsVersion;
        }
        List<ShotSpots.Point> t = ShotSpots.build(copy);
        List<String> misses = ShotSpots.check(t, gr, dr);
        synchronized (this) {
            table = t;
            tableMisses = misses;
            tableVersion = version;
            tableGrip = gr;
            tableDrag = dr;
            tableWords = t.isEmpty() ? "The table is empty: add spots first."
                    : misses.isEmpty() ? String.format(Locale.ROOT, "Table: %d points, every one scores in the physics. Ready to export.", t.size())
                    : String.format(Locale.ROOT, "Table: %d points, %d MISS, so it will not be exported. Add or fix spots near: %s", t.size(), misses.size(),
                    String.join("; ", misses.subList(0, Math.min(12, misses.size()))) + (misses.size() > 12 ? "; ..." : ""));
            status = tableWords;
            changed();
        }
    }

    /** Writes the table for the robot, only if it was built from the current spots, grip and drag and every point
     *  scores; otherwise builds and checks it first. Returns true if written. */
    boolean exportTable() {
        boolean fresh;
        synchronized (this) {
            fresh = table != null && tableVersion == spotsVersion && tableGrip == grip && tableDrag == drag;
        }
        if (!fresh) buildTable();
        List<ShotSpots.Point> t;
        String comment;
        synchronized (this) {
            if (table.isEmpty() || !tableMisses.isEmpty()) {
                status = "Not exported. " + tableWords;
                changed();
                return false;
            }
            t = table;
            comment = String.format(Locale.ROOT, "From %d saved spots; grip %.4f, drag %.4f; hood %s.", spots.size(), grip, drag,
                    movingHood ? "moving" : String.format(Locale.ROOT, "fixed at %.1f deg", hoodDeg));
        }
        try {
            if (exportFile.getParent() != null) java.nio.file.Files.createDirectories(exportFile.getParent());
            java.nio.file.Files.write(exportFile, ShotSpots.export(t, comment).getBytes(java.nio.charset.StandardCharsets.UTF_8));
        } catch (Exception e) {
            synchronized (this) {
                status = "Could not write the table: " + e.getMessage();
                changed();
            }
            return false;
        }
        synchronized (this) {
            status = String.format(Locale.ROOT, "Exported %d points to %s. The robot uses it only with SHOT_MAP_ENABLED on.", t.size(), exportFile.getFileName());
            changed();
        }
        return true;
    }

    /** A point recorded in RED's frame for one of RED's cells, moved to the alliance and cell on screen. */
    synchronized double[] viewPoint(double[] p, FieldTargets.Cell recordedFor) {
        double x = p[0], y = p[1];
        if (recordedFor != cell) y = -y;   // the other cell: reflect
        if (alliance == Alliance.BLUE) {    // BLUE: half a turn about the centre, which also swaps the cell's name
            x = -x;
            y = -y;
        }
        return new double[] {x, y};
    }

    void saveTestShot() {
        ShotFit.Volley v = new ShotFit.Volley();
        String problem = null;
        synchronized (this) {
            try {
                double x = num(typed.get("tsX")), y = num(typed.get("tsY"));
                v.distanceIn = num(typed.get("tsDistance"));
                if (!Double.isNaN(x) && !Double.isNaN(y)) {
                    v.x = x;
                    v.y = y;
                    double[] c = FieldTargets.cellAimPoint(Alliance.RED, y > 0 ? FieldTargets.Cell.NORTH : FieldTargets.Cell.SOUTH);
                    v.distanceIn = Math.round(Math.hypot(c[0] - x, c[1] - y) * 10) / 10.0;
                }
                v.wheelRpm = num(typed.get("tsRpm"));
                v.made = (int) num(typed.get("tsMade"));
                v.longs = (int) orZero(num(typed.get("tsLong")));
                v.shorts = (int) orZero(num(typed.get("tsShort")));
                v.balls = v.made + v.longs + v.shorts;
                v.note = "entered in the Shot Lab";
                if (Double.isNaN(v.distanceIn) || v.distanceIn < 20 || v.distanceIn > 90) problem = "Type the distance (20 to 90 in), or the turret's x and y.";
                else if (Double.isNaN(v.wheelRpm) || v.wheelRpm < 1000) problem = "Type the wheel's rpm just before the volley.";
                else if (v.balls <= 0 || v.made < 0 || v.longs < 0 || v.shorts < 0) problem = "Type how many went in, went long and fell short.";
            } catch (NumberFormatException e) {
                problem = "Those are not all numbers.";
            }
            if (problem != null) {
                status = problem;
                changed();
                return;
            }
        }
        try {
            ShotFit.append(csv, v);
        } catch (Exception e) {
            synchronized (this) {
                status = "Could not save: " + e.getMessage();
                changed();
            }
            return;
        }
        synchronized (this) {
            loadVolleys();
            status = String.format(Locale.ROOT, "Saved: %.0f in, %.0f rpm, %d in, %d long, %d short. Press Fit to use it.", v.distanceIn, v.wheelRpm,
                    v.made, v.longs, v.shortCount());
            changed();
        }
    }

    private static double num(String s) {
        return s == null || s.isEmpty() ? Double.NaN : Double.parseDouble(s);
    }

    private static double orZero(double v) {
        return Double.isNaN(v) ? 0 : v;
    }

    void runFit() {
        List<ShotFit.Volley> vs;
        synchronized (this) {
            vs = new ArrayList<>(volleys);
        }
        ShotFit.Fit f = ShotFit.fit(vs);
        synchronized (this) {
            fit = f;
            status = "Fit done. Press \"Use the fit\" to shoot with it.";
            changed();
        }
    }

    @Override
    public void onChange(Runnable r) {
        listeners.add(r);
    }

    protected void changed() {
        for (Runnable r : listeners) r.run();
    }

    // ---- the physics answer ----

    /** What the physics says about one shot, and how far off it can be. */
    static final class Answer {
        ShotCalc.Result result;
        /** Room for error, rpm below / above and degrees right / left, as far as it was tried; NaN when it misses. */
        double rpmDown = Double.NaN, rpmUp = Double.NaN, aimMinus = Double.NaN, aimPlus = Double.NaN;
        ShotCalc.Result today;
        ShotCalc.Shot todayShot;
    }

    /** The first answer for one shot: itself and today's robot from the same spot. Pure: any thread. */
    static Answer compute(ShotCalc.Shot s, ShotCalc.Shot today) {
        Answer a = new Answer();
        ShotCalc.Result[] r = new ShotCalc.Result[2];
        IntStream.range(0, today == null ? 1 : 2).parallel().forEach(i -> r[i] = ShotCalc.shoot(i == 0 ? s : today));
        a.result = r[0];
        a.todayShot = today;
        a.today = r[1];
        return a;
    }

    /** The second answer: how far off the speed and the aim can be and still score (only if it scores). Pure. */
    static void room(ShotCalc.Shot s, Answer a) {
        if (!a.result.scored) return;
        boolean[] up = new boolean[RPM_STEPS], down = new boolean[RPM_STEPS], plus = new boolean[AIM_STEPS], minus = new boolean[AIM_STEPS];
        IntStream.range(0, 2 * RPM_STEPS + 2 * AIM_STEPS).parallel().forEach(i -> {
            if (i < RPM_STEPS) up[i] = ShotCalc.seats(s.copy().rpm(s.rpm + RPM_STEP * (i + 1)));
            else if (i < 2 * RPM_STEPS) down[i - RPM_STEPS] = ShotCalc.seats(s.copy().rpm(s.rpm - RPM_STEP * (i - RPM_STEPS + 1)));
            else if (i < 2 * RPM_STEPS + AIM_STEPS) {
                int k = i - 2 * RPM_STEPS;
                plus[k] = ShotCalc.seats(s.copy().yawErr(AIM_STEP_DEG * (k + 1)));
            } else {
                int k = i - 2 * RPM_STEPS - AIM_STEPS;
                minus[k] = ShotCalc.seats(s.copy().yawErr(-AIM_STEP_DEG * (k + 1)));
            }
        });
        a.rpmUp = RPM_STEP * run(up);
        a.rpmDown = RPM_STEP * run(down);
        a.aimPlus = AIM_STEP_DEG * run(plus);
        a.aimMinus = AIM_STEP_DEG * run(minus);
    }

    /** How many steps in a row still score. */
    private static int run(boolean[] ok) {
        int n = 0;
        while (n < ok.length && ok[n]) n++;
        return n;
    }

    void submitPhysics() {
        long g;
        ShotCalc.Shot s, t;
        synchronized (this) {
            g = gen;
            s = shot();
            t = todayShot();
            submittedAtNs = System.nanoTime();   // the window's own timing, not a simulated clock
            status = "Working out the real shot...";
        }
        busy.incrementAndGet();
        Runnable job = () -> {
            try {
                synchronized (this) {
                    if (g != gen) return;   // already out of date: skip the work
                }
                Answer a = compute(s, t);
                if (!accept(g, a)) return;
                room(s, a);
                acceptRoom(g, a);
            } finally {
                busy.decrementAndGet();
            }
        };
        if (background) physics.submit(job);
        else job.run();
    }

    /** Shows an answer if it is for the shot on screen now; drops it if anything changed since. True if shown. */
    synchronized boolean accept(long forGen, Answer a) {
        if (forGen != gen) return false;
        shown = a.result;
        shownIsPhysics = true;
        lastPhysicsMs = (System.nanoTime() - submittedAtNs) / 1e6;
        room = a.result.scored ? "Working out the room for error..." : "No room: it misses. Try Best shot or Best aim.";
        todayLines = new ArrayList<>();
        if (a.today != null) {
            todayLines.add(String.format(Locale.ROOT, "Today's Comp TeleOp here (%s): aims at (%.1f, %.1f), %.0f rpm%s: %s.", manual ? "MANUAL" : "turret mode",
                    a.todayShot.aimX, a.todayShot.aimY, a.todayShot.rpm,
                    movingHood ? String.format(Locale.ROOT, ", hood %.1f deg", a.todayShot.hoodDeg) : "", a.today.words()));
        }
        status = String.format(Locale.ROOT, "Real physics answer in %.0f ms.", lastPhysicsMs);
        changed();
        return true;
    }

    /** Shows the room for error, if still for the shot on screen. */
    synchronized boolean acceptRoom(long forGen, Answer a) {
        if (forGen != gen || !a.result.scored) return false;
        lastRoomMs = (System.nanoTime() - submittedAtNs) / 1e6;
        room = String.format(Locale.ROOT, "Still in with the speed %s rpm slower or %s faster; the aim %s deg right or %s left",
                fmtRoom(a.rpmDown, RPM_STEP * RPM_STEPS), fmtRoom(a.rpmUp, RPM_STEP * RPM_STEPS),
                fmtRoom(a.aimMinus, AIM_STEP_DEG * AIM_STEPS), fmtRoom(a.aimPlus, AIM_STEP_DEG * AIM_STEPS));
        lastRoom = a;
        status = String.format(Locale.ROOT, "Real physics answer in %.0f ms; room for error in %.0f ms.", lastPhysicsMs, lastRoomMs);
        changed();
        return true;
    }

    private static String fmtRoom(double v, double max) {
        if (Double.isNaN(v)) return "?";
        return (v >= max ? "over " : "") + (v == Math.rint(v) ? String.format(Locale.ROOT, "%.0f", v) : String.format(Locale.ROOT, "%.1f", v));
    }

    // ---- the heat map ----

    void submitHeat() {
        long g;
        Alliance a;
        FieldTargets.Cell c;
        boolean moving, man;
        double hood, gr, dr;
        synchronized (this) {
            g = ++heatGen;
            man = manual;
            a = alliance;
            c = cell;
            moving = movingHood;
            hood = hoodDeg;
            gr = grip;
            dr = drag;
        }
        busy.incrementAndGet();
        Runnable job = () -> {
            try {
                synchronized (this) {
                    if (g != heatGen) return;
                }
                List<double[]> pts = heatPoints(a, c);
                int[] levels = new int[pts.size()];
                IntStream.range(0, pts.size()).parallel().forEach(i -> {
                    synchronized (this) {
                        if (g != heatGen) return;
                    }
                    levels[i] = heatLevel(pts.get(i), a, c, man, moving, hood, gr, dr);
                });
                synchronized (this) {
                    if (g != heatGen) return;
                    heatX = pts.stream().mapToDouble(p -> p[0]).toArray();
                    heatY = pts.stream().mapToDouble(p -> p[1]).toArray();
                    heatLevel = levels;
                    changed();
                }
            } finally {
                busy.decrementAndGet();
            }
        };
        if (background) heat.submit(job);
        else job.run();
    }

    /** The squares' centres: the legal area for this cell, every HEAT_STEP_IN. */
    static List<double[]> heatPoints(Alliance a, FieldTargets.Cell c) {
        List<double[]> out = new ArrayList<>();
        for (double x = -60; x <= 60; x += HEAT_STEP_IN) {
            for (double y = -60; y <= 60; y += HEAT_STEP_IN) {
                double[] k = clampRobot(a, c, x, y);
                if (k[0] == x && k[1] == y) out.add(new double[] {x, y});
            }
        }
        return out;
    }

    /** 0 misses, 1 in but not with the speed or aim a little off, 2 in with them too; today's Comp TeleOp (as todayShot). */
    static int heatLevel(double[] p, Alliance a, FieldTargets.Cell c, boolean manual, boolean moving, double hood, double gr, double dr) {
        ShotCalc.Shot s = today(new ShotCalc.Shot().pivot(p[0], p[1]).target(a, c).hood(hood).grip(gr).drag(dr), manual, moving);
        return level(s);
    }

    /** The V3 Testing TeleOp's fixed-hood table instead (ShotTable.fixedHoodRpmAt). */
    static int heatLevelFixedTable(double[] p, Alliance a, FieldTargets.Cell c, double hood, double gr, double dr) {
        double[] aim = FieldTargets.shotAimPoint(a, c);
        ShotCalc.Shot s = new ShotCalc.Shot().pivot(p[0], p[1]).target(a, c).aim(aim[0], aim[1]).hood(hood).grip(gr).drag(dr);
        return level(s.rpm(ShotTable.fixedHoodRpmAt(s.distanceIn())));
    }

    static int level(ShotCalc.Shot s) {
        if (!ShotCalc.seats(s)) return 0;
        for (ShotCalc.Shot e : new ShotCalc.Shot[] {s.copy().rpm(s.rpm - HEAT_RPM), s.copy().rpm(s.rpm + HEAT_RPM),
                s.copy().yawErr(-HEAT_AIM_DEG), s.copy().yawErr(HEAT_AIM_DEG)}) {
            if (!ShotCalc.seats(e)) return 1;
        }
        return 2;
    }

    // ---- the searches ----

    private void runSearch(String what, Consumer<Long> job) {
        long g;
        synchronized (this) {
            g = gen;
            status = what;
            changed();
        }
        busy.incrementAndGet();
        Runnable r = () -> {
            try {
                job.accept(g);
            } finally {
                busy.decrementAndGet();
            }
        };
        if (background) search.submit(r);
        else r.run();
    }

    /** The speeds (20 rpm steps) that score, longest unbroken run: {lowest, highest}, or null. */
    static int[] window(ShotCalc.Shot s) {
        int lo = 2000, hi = 5000, n = (hi - lo) / 20 + 1;
        boolean[] ok = new boolean[n];
        IntStream.range(0, n).parallel().forEach(i -> ok[i] = ShotCalc.seats(s.copy().rpm(lo + 20 * i)));
        int bestStart = -1, bestLen = 0;
        for (int i = 0; i < n; ) {
            if (!ok[i]) {
                i++;
                continue;
            }
            int j = i;
            while (j < n && ok[j]) j++;
            if (j - i > bestLen) {
                bestLen = j - i;
                bestStart = i;
            }
            i = j;
        }
        return bestLen == 0 ? null : new int[] {lo + 20 * bestStart, lo + 20 * (bestStart + bestLen - 1)};
    }

    /** Best shot: the middle of the widest run of scoring speeds; in Moving mode, at the hood where it is widest. */
    void bestShot(long g) {
        ShotCalc.Shot s = shot();
        double bestHood = s.hoodDeg;
        int[] best = null;
        double[] hoods = movingHood ? IntStream.rangeClosed(15, 25).asDoubleStream().toArray() : new double[] {s.hoodDeg};
        for (double h : hoods) {
            int[] w = window(s.copy().hood(h));
            if (w != null && (best == null || w[1] - w[0] > best[1] - best[0])) {
                best = w;
                bestHood = h;
            }
        }
        synchronized (this) {
            if (g != gen) {
                status = "Best shot: dropped, the shot changed while it ran.";
                changed();
                return;
            }
            if (best == null) {
                status = "Best shot: nothing from 2000 to 5000 rpm scores from here" + (movingHood ? " at any hood." : " at this hood.");
                changed();
                return;
            }
            rpm = Math.round((best[0] + best[1]) / 20.0) * 10.0;
            hoodDeg = bestHood;
            quick();
            status = String.format(Locale.ROOT, "Best shot: %d to %d rpm score%s; set to the middle, %.0f rpm.", best[0], best[1],
                    movingHood ? String.format(Locale.ROOT, " at hood %.0f deg", bestHood) : "", rpm);
        }
        submitPhysics();
    }

    /** How many of the shot and its four small errors (speed +-HEAT_RPM, aim +-HEAT_AIM_DEG) score. */
    static int robustness(ShotCalc.Shot s) {
        int n = 0;
        for (ShotCalc.Shot e : new ShotCalc.Shot[] {s, s.copy().rpm(s.rpm - HEAT_RPM), s.copy().rpm(s.rpm + HEAT_RPM),
                s.copy().yawErr(-HEAT_AIM_DEG), s.copy().yawErr(HEAT_AIM_DEG)}) {
            if (ShotCalc.seats(e)) n++;
        }
        return n;
    }

    /** Best aim: of aim points across the cell (2 in steps) and toward its opening (2 in steps), the one where the
     *  shot and its small errors score most, then with the most inches to spare. */
    void bestAim(long g) {
        ShotCalc.Shot s = shot();
        double[] m = FieldTargets.cellAimPoint(s.alliance, s.cell);
        double out = s.cell == FieldTargets.Cell.NORTH ? 1 : -1;
        List<double[]> cands = new ArrayList<>();
        for (double across = -6; across <= 6; across += 2) for (double along = 0; along <= 12; along += 2) cands.add(new double[] {m[0] + across, m[1] + out * along});
        double[][] score = new double[cands.size()][];
        IntStream.range(0, cands.size()).parallel().forEach(i -> {
            ShotCalc.Shot c = s.copy().aim(cands.get(i)[0], cands.get(i)[1]);
            int r = robustness(c);
            double spare = r > 0 ? ShotCalc.shoot(c).spareIn : -99;
            score[i] = new double[] {r, Double.isNaN(spare) ? -99 : spare};
        });
        int best = 0;
        for (int i = 1; i < score.length; i++) {
            if (score[i][0] > score[best][0] || (score[i][0] == score[best][0] && score[i][1] > score[best][1])) best = i;
        }
        synchronized (this) {
            if (g != gen) {
                status = "Best aim: dropped, the shot changed while it ran.";
                changed();
                return;
            }
            if (score[best][0] == 0) {
                status = "Best aim: no aim point on the cell scores at this speed. Try Best shot first.";
                changed();
                return;
            }
            aimX = cands.get(best)[0];
            aimY = cands.get(best)[1];
            aimRobot();
            quick();
            status = String.format(Locale.ROOT, "Best aim: (%.0f, %.0f), %.0f of 5 small errors still in.", aimX, aimY, score[best][0]);
        }
        submitPhysics();
    }

    // ---- the view ----

    @Override
    public synchronized ShotLabView view() {
        ShotLabView v = new ShotLabView();
        boolean north = cell == FieldTargets.Cell.NORTH;
        v.red = alliance == Alliance.RED;
        v.north = north;
        v.robotX = robotX;
        v.robotY = robotY;
        v.robotHeadingRad = headingRad;
        double[] p = pivot();
        v.pivotX = p[0];
        v.pivotY = p[1];
        v.aimX = aimX;
        v.aimY = aimY;
        double[] ta = FieldTargets.shotAimPoint(alliance, cell);
        v.todayAimX = ta[0];
        v.todayAimY = ta[1];
        v.manual = manual;
        v.movingHood = movingHood;
        v.hoodDeg = hoodDeg;
        v.rpm = rpm;
        v.grip = grip;
        v.dragPerInch = drag;
        v.openingHalfWidthIn = BiobuzzHive.HALF_WIDTH_X_IN;
        v.openingHalfHeightIn = BiobuzzHive.CELL_HEIGHT_IN / 2;
        v.ballRadiusIn = ShotCalc.BALL_RADIUS_IN;
        for (boolean red : new boolean[] {true, false}) {
            // This alliance's hive with the chosen cell up; the other one turned the same way round the field's centre.
            boolean up = red == v.red ? north : !north;
            v.cellBoxes.add(cellBox(red, up, up));
            v.cellBoxes.add(cellBox(red, !up, up));
        }
        v.opening = opening(v.red, north);
        ShotCalc.Shot s = shot();
        ShotCalc.Result r = shown;
        if (r != null) {
            v.arc = r.flight;
            v.arcIsPhysics = shownIsPhysics;
            v.crossAcrossIn = north ? -r.crossAcrossIn : r.crossAcrossIn;
            v.crossUpIn = r.crossUpIn;
            if (shownIsPhysics) {
                v.verdictSign = r.scored ? 1 : -1;
                v.verdict = r.words();
            } else {
                v.verdictSign = 0;
                v.verdict = "Quick path: " + (!r.reachedOpening() ? "never reaches the opening"
                        : String.format(Locale.ROOT, "%.1f in to spare", r.spareIn)) + " (checking...)";
            }
            v.room = room;
            double turret = Math.toDegrees(Math.IEEEremainder(s.yawRad() - headingRad, 2 * Math.PI)) + 0.0;
            if (Math.abs(turret) < 0.05) turret = 0;
            v.lines.add(String.format(Locale.ROOT, "Distance %.1f in (turret to the cell's middle).", s.distanceIn()));
            v.lines.add(String.format(Locale.ROOT, "Shot points %.0f deg on the field (0 = toward BLUE's wall, 90 = away from the audience); turret %.0f deg from the robot's front%s.",
                    Math.toDegrees(s.yawRad()), turret, Math.abs(turret) > TURRET_LIMIT_DEG ? " - PAST ITS 155 DEG LIMIT" : ""));
            v.lines.add(String.format(Locale.ROOT, "Wheel %.0f rpm. Hood %.1f deg from vertical: the ball leaves %.1f deg above the floor at %.0f in/s.",
                    rpm, hoodDeg, r.launchAngleDeg, r.launchSpeedInPerS));
            if (r.reachedOpening()) {
                v.lines.add(String.format(Locale.ROOT, "%.2f s to the opening, coming %s at %.0f deg.", r.flightTimeS,
                        r.entryAngleDeg >= 0 ? "down" : "up", Math.abs(r.entryAngleDeg)));
            }
            v.lines.addAll(todayLines);
            v.lines.add(String.format(Locale.ROOT, "Grip %.3f, air drag %.4f per inch.", grip, drag));
        }
        v.status = status + heatStatus();
        v.heatX = heatX;
        v.heatY = heatY;
        v.heatLevel = heatLevel;
        v.heatStepIn = HEAT_STEP_IN;
        v.heatTitle = String.format(Locale.ROOT, "Squares: today's Comp TeleOp (" + (manual ? "MANUAL, 3150 rpm everywhere" : "turret mode, its table's speed") + ") and aim point from there. Green: still in with the speed %.0f rpm or the aim %.1f deg off. Yellow: in, with less room. Red: misses.",
                HEAT_RPM, HEAT_AIM_DEG);
        v.fields.put("alliance", alliance.name());
        v.fields.put("cell", north ? "North (far side)" : "South (audience side)");
        v.fields.put("robotX", f1(robotX));
        v.fields.put("robotY", f1(robotY));
        v.fields.put("headingDeg", f1(Math.toDegrees(Math.IEEEremainder(headingRad, 2 * Math.PI))));
        v.fields.put("manual", Boolean.toString(manual));
        v.fields.put("aimX", f1(aimX));
        v.fields.put("aimY", f1(aimY));
        v.fields.put("hood", movingHood ? "Moving hood" : "Fixed hood");
        v.fields.put("hoodDeg", f1(hoodDeg));
        v.fields.put("rpm", String.format(Locale.ROOT, "%.0f", rpm));
        v.fields.put("grip", String.format(Locale.ROOT, "%.4f", grip));
        v.fields.put("drag", String.format(Locale.ROOT, "%.4f", drag));
        for (int[] g : volleyGroups()) {
            ShotFit.Volley first = volleys.get(g[0]);
            int made = 0, balls = 0;
            for (int i : g) {
                made += volleys.get(i).made;
                balls += volleys.get(i).balls;
            }
            double[] q = viewPoint(first.pivot(), first.cell());
            int level = made == balls ? 2 : made > 0 ? 1 : 0;
            v.marks.add(new ShotLabView.Mark(q[0], q[1], Double.NaN, Double.NaN, level,
                    String.format(Locale.ROOT, "%.0f in: %d/%d", first.distanceIn, made, balls), false));
        }
        for (ShotSpots.Spot sp : spotsHere()) {
            v.marks.add(new ShotLabView.Mark(sp.x, sp.y, sp.aimX, sp.aimY, 3, (sp == picked ? "> " : "") + sp.name + " " + Math.round(sp.rpm), true));
        }
        v.fields.put("follow", Boolean.toString(follow));
        v.fields.put("spotsText", String.format(Locale.ROOT, "%d spots for this cell, %d in all.%s%s", spotsHere().size(), spots.size(),
                picked == null ? "" : " Picked: " + picked.name + ".", tableWords.isEmpty() ? "" : "<br>" + tableWords));
        v.fields.put("fitText", fit == null
                ? volleys.size() + " real volleys on the field (circles; a number is made / fired). No position recorded: drawn straight out at their distance. Press Fit."
                : String.join("<br>", fit.words));
        addToView(v);
        return v;
    }

    /** For the phases that draw more. */
    protected void addToView(ShotLabView v) {
    }

    private String heatStatus() {
        return heatLevel.length == 0 || busy.get() > 0 ? "  Heat map: working..." : "";
    }

    static final double TURRET_LIMIT_DEG = 155;

    private static String f1(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }

    /** A field point of a hive's cell frame (x along the axle, y along the bar, z up, before the tilt). */
    static double[] hivePoint(boolean red, boolean northUp, double lx, double ly, double lz) {
        double th = BiobuzzHive.angleWithUp(northUp);
        double px = red ? -FieldTargets.HIVE_PIVOT_X_IN : FieldTargets.HIVE_PIVOT_X_IN;
        return new double[] {px + lx, ly * Math.cos(th) - lz * Math.sin(th), BiobuzzHive.AXLE_Z_IN + ly * Math.sin(th) + lz * Math.cos(th)};
    }

    private static double[] cellBox(boolean red, boolean northCell, boolean northUp) {
        double w = BiobuzzHive.HALF_WIDTH_X_IN, i = BiobuzzHive.INNER_WALL_Y_IN, o = BiobuzzHive.OUTER_FACE_Y_IN, h = BiobuzzHive.CELL_HEIGHT_IN;
        double y0 = northCell ? i : -o, y1 = northCell ? o : -i;
        double[][] local = {{-w, y0, 0}, {w, y0, 0}, {w, y1, 0}, {-w, y1, 0}, {-w, y0, h}, {w, y0, h}, {w, y1, h}, {-w, y1, h}};
        double[] out = new double[24];
        for (int k = 0; k < 8; k++) System.arraycopy(hivePoint(red, northUp, local[k][0], local[k][1], local[k][2]), 0, out, 3 * k, 3);
        return out;
    }

    /** The up cell's opening, lip first: 4 corners. */
    static double[] opening(boolean red, boolean north) {
        double w = BiobuzzHive.HALF_WIDTH_X_IN, y = north ? BiobuzzHive.OUTER_FACE_Y_IN : -BiobuzzHive.OUTER_FACE_Y_IN, h = BiobuzzHive.CELL_HEIGHT_IN;
        double[][] local = {{-w, y, 0}, {w, y, 0}, {w, y, h}, {-w, y, h}};
        double[] out = new double[12];
        for (int k = 0; k < 4; k++) System.arraycopy(hivePoint(red, north, local[k][0], local[k][1], local[k][2]), 0, out, 3 * k, 3);
        return out;
    }

    @Override
    public List<Control> controls() {
        List<Control> c = new ArrayList<>();
        String where = "Where the robot shoots from";
        c.add(new Control(Control.Kind.CHOICE, where, "alliance", "Alliance", "RED", "BLUE"));
        c.add(new Control(Control.Kind.CHOICE, where, "cell", "Cell", "South (audience side)", "North (far side)"));
        c.add(new Control(Control.Kind.FIELD, where, "robotX", "Robot x, in"));
        c.add(new Control(Control.Kind.FIELD, where, "robotY", "Robot y, in"));
        c.add(new Control(Control.Kind.CHECK, where, "manual", "MANUAL: the robot turns to aim"));
        c.add(new Control(Control.Kind.FIELD, where, "headingDeg", "Robot heading, deg"));
        c.add(new Control(Control.Kind.FIELD, where, "aimX", "Aim point x, in"));
        c.add(new Control(Control.Kind.FIELD, where, "aimY", "Aim point y, in"));
        c.add(new Control(Control.Kind.BUTTON, where, "todayAim", "Use today's aim point"));
        c.add(new Control(Control.Kind.BUTTON, where, "mirrorAlliance", "Mirror to the other alliance"));
        c.add(new Control(Control.Kind.BUTTON, where, "mirrorCell", "Mirror to the other cell"));
        String shooter = "The shooter";
        c.add(new Control(Control.Kind.CHOICE, shooter, "hood", "Hood", "Fixed hood", "Moving hood"));
        c.add(new Control(Control.Kind.FIELD, shooter, "hoodDeg", "Hood, deg from vertical"));
        c.add(new Control(Control.Kind.FIELD, shooter, "rpm", "Wheel speed, rpm"));
        c.add(new Control(Control.Kind.FIELD, shooter, "grip", "Grip (share of wheel speed)"));
        c.add(new Control(Control.Kind.FIELD, shooter, "drag", "Air drag, per inch"));
        c.add(new Control(Control.Kind.BUTTON, shooter, "todaySpeed", "Use today's table speed"));
        c.add(new Control(Control.Kind.BUTTON, shooter, "bestShot", "Best shot (speed in the middle)"));
        c.add(new Control(Control.Kind.BUTTON, shooter, "bestAim", "Best aim (most room)"));
        c.add(new Control(Control.Kind.NOTE, shooter, "", "Drag the robot or the pink aim point on the field. Numbers: type, then Enter."));
        String tests = "Test shots on the real robot";
        c.add(new Control(Control.Kind.FIELD, tests, "tsDistance", "Distance, in"));
        c.add(new Control(Control.Kind.FIELD, tests, "tsX", "or turret x, in"));
        c.add(new Control(Control.Kind.FIELD, tests, "tsY", "and turret y, in"));
        c.add(new Control(Control.Kind.FIELD, tests, "tsRpm", "Wheel rpm just before"));
        c.add(new Control(Control.Kind.FIELD, tests, "tsMade", "Went in"));
        c.add(new Control(Control.Kind.FIELD, tests, "tsLong", "Went long"));
        c.add(new Control(Control.Kind.FIELD, tests, "tsShort", "Fell short"));
        c.add(new Control(Control.Kind.BUTTON, tests, "saveTestShot", "Save test shot (to the CSV)"));
        c.add(new Control(Control.Kind.BUTTON, tests, "fit", "Fit grip and drag"));
        c.add(new Control(Control.Kind.BUTTON, tests, "useFit", "Use the fit"));
        c.add(new Control(Control.Kind.NOTE, tests, "fitText", ""));
        String saved = "Saved spots and the robot's table";
        c.add(new Control(Control.Kind.BUTTON, saved, "addSpot", "Add this spot"));
        c.add(new Control(Control.Kind.BUTTON, saved, "updateSpot", "Update the picked spot"));
        c.add(new Control(Control.Kind.BUTTON, saved, "deleteSpot", "Delete the picked spot"));
        c.add(new Control(Control.Kind.CHECK, saved, "follow", "Follow the blended aim"));
        c.add(new Control(Control.Kind.BUTTON, saved, "mirrorSpots", "Copy to the other three cells"));
        c.add(new Control(Control.Kind.BUTTON, saved, "saveSpots", "Save spots"));
        c.add(new Control(Control.Kind.BUTTON, saved, "loadSpots", "Load spots"));
        c.add(new Control(Control.Kind.BUTTON, saved, "buildTable", "Build and check the table"));
        c.add(new Control(Control.Kind.BUTTON, saved, "exportTable", "Export the table for the robot"));
        c.add(new Control(Control.Kind.NOTE, saved, "spotsText", ""));
        addControls(c);
        return c;
    }

    /** For the phases that add controls. */
    protected void addControls(List<Control> c) {
    }

    /** Stops the background threads. */
    public void shutdown() {
        physics.shutdownNow();
        heat.shutdownNow();
        search.shutdownNow();
    }
}
