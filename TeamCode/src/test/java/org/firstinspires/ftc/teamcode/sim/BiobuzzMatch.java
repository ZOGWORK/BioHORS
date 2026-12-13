package org.firstinspires.ftc.teamcode.sim;

import org.horizon36596.simloop.field.GamePiece;
import org.horizon36596.simloop.field.GamePieceTracker;
import org.horizon36596.simloop.field.TriggerVolume;
import org.horizon36596.zenith.Json;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.wpi.math.Pose2d;
import org.psilynx.psikit.core.wpi.math.Pose3d;
import org.psilynx.psikit.core.wpi.math.Translation3d;

import java.util.ArrayList;
import java.util.List;

/**
 * The BIOBUZZ field around the simulated robot during AUTO: where the pollen is, what the robot
 * really holds, what its launches really do, and the hive cells and tips. Built from the project's
 * own field file (autos/field/biobuzz.field.json), so a corrected measurement there moves it.
 *
 * It reads only the simulated WORLD (BioHorsSim: the plant's true pose, the motors' real power, the
 * gate servo's real position), never what the robot code believes.
 *
 * Model, stated plainly (every number labelled; none measured on a robot):
 *  - Intake: a pollen is taken in when it overlaps the intake mouth (robot.json mouths[0]) while
 *    the intake motors run inward and the robot holds fewer than 4.
 *  - Flower: a running intake whose mouth is at a flower's retrieval opening (the face of the
 *    flower's foot toward the field), facing it, WITH THE FLOWER BAR DOWN (its servo really at the
 *    down position), pulls one pollen from the bottom every FLOWER_S_PER_PIECE.
 *  - Launch: with the pollen gate really open, the intake feeding and the pollen flywheel at
 *    least LAUNCH_MIN_RPM, one pollen leaves every LAUNCH_S_PER_PIECE.
 *  - A launch flies to the alliance's up cell only from that cell's floor quarter, outboard of its
 *    outer face, facing the cell within LAUNCH_CONE_DEG. Otherwise it lands loose (a miss). It
 *    scores when it lands in the cell, FLIGHT_S later, not when it leaves the robot.
 *  - Tip: a cell tips when the pollen that has landed in it reaches the field file's tip table
 *    entry for the nectar in it (rules.tipTable, the season's [8, 7, 6, 3, 1, 0]). The cell empties
 *    and the other comes up. A pollen that lands in the cell within TIP_CATCH_S after it tipped
 *    still goes in (the cell is only starting to swing) and spills with the load; later, it misses.
 *  - Physics mode (usePhysics): every pollen is a real ball in SimLoop's game-piece physics. The
 *    garden's lie loose on the floor and the intake takes one when its mouth (robot.json, a
 *    TriggerVolume) is over it while both intake motors run inward; the preloads and a flower's
 *    pollen are held pieces; each launch fires the next held ball from the CAD shooter exit at the
 *    speed the flywheel's real rpm gives (ShotModel), into the physics hive (BiobuzzHive). A pollen
 *    scores when it first seats in one of the hive's cells; a tip is the hive swinging from one
 *    stop to the other under the load; the tipped cell's pollen roll out onto the floor, where the
 *    intake can take them again. A miss falls, bounces and rolls. The staged nectar is not
 *    modelled there, and the flowers still hand over their pollen by the rule above.
 *  - Intake load: each pollen aboard slows both intake motors by INTAKE_LOAD_PER_PIECE while they
 *    run inward, which is what the robot's intake-encoder pollen count reads.
 *  - Contact: the footprint (robot.json) against the field file's low obstacles (hive frame
 *    bars and legs, flower feet) and the walls.
 *
 * For AdvantageScope (2026-2027 Field, 2D or 3D Field tab) it logs the robot's true pose as
 * Field/Robot and every pollen as Field/Pollen: the garden line, the flower columns, the ones
 * aboard (in a line on the robot's floor), each launch flying a gravity arc that drops into the
 * cell, the ones in the hive cells, misses, and a tipped cell's load falling out of the cell and
 * bouncing to rest on the floor (drawn only: the flights and the spill are not modelled as
 * collectable, and scoring is the rule above). With the custom robot
 * model (advantagescope/Robot_BioHORS) it also logs Field/RobotComponents: the pollen and nectar
 * flywheels, spinning at their true rpm.
 */
public final class BiobuzzMatch {

    static final double FLOWER_S_PER_PIECE = 0.15;  // APPROX (DSim, per Zenith's BIOBUZZ ledger)
    static final double LAUNCH_S_PER_PIECE = 0.30;  // PLACEHOLDER: real launch cadence NEEDS MEASUREMENT
    static final double LAUNCH_MIN_RPM = 1440.0;    // PLACEHOLDER: 90 % of the 1600 rpm test target
    static final double LAUNCH_CONE_DEG = 15.0;     // PLACEHOLDER: how far off the cell a launch still goes in
    static final double END_OF_AUTO_CHECK_S = 29.5;   // SET BY HAND: after both autos park (~26.5 s), before AUTO ends
    static final double OPENING_REACH_IN = 2.0;     // PLACEHOLDER: mouth to retrieval opening
    static final double FLOWER_FACING_RAD = Math.toRadians(25.0);   // SET BY HAND: "facing the flower" for the bar check
    static final double FACING_CONE_DEG = 25.0;     // PLACEHOLDER
    static final double CONTACT_TOLERANCE_IN = 0.25;
    // MEASURED FROM CAD: each flywheel's 8 mm shaft centre, in the robot frame (docs/ROBOT_CAD.md).
    // advantagescope/Robot_BioHORS/config.json zeroes the components at these same points.
    static final double POLLEN_AXLE_FORWARD_IN = -5.3945, POLLEN_AXLE_UP_IN = 11.613;
    // MEASURED FROM CAD (advantagescope/tools/step_to_glb.py): the intake's four spinning axles,
    // front to back (1st stage roller, 2nd stage roller, transfer roller, gecko wheels), and the
    // flower bar's servo axis, robot frame {forward, up} inches. All turn about the robot's +y (left).
    static final double[][] INTAKE_AXLES_IN = {{8.2783, 4.8845}, {4.7815, 6.0181}, {1.42, 6.9806}, {-0.8624, 6.6342}};
    static final double FLOWER_BAR_PIVOT_FORWARD_IN = 6.9072, FLOWER_BAR_PIVOT_UP_IN = 4.8809;
    // Drawing only. The intake motor: the 1150 rpm goBILDA Yellow Jacket the CAD shows, 145.1 ticks
    // per output rev (SPEC for that motor; 2800 ticks/s free is its 1158 rpm). PLACEHOLDER: every
    // roller turns 1:1 with it (the CAD has no belts or gears to read a ratio from).
    static final double INTAKE_TICKS_PER_REV = 145.1;
    // MEASURED FROM CAD (advantagescope/Robot_BioHORS): the fixed frame's front, and the flower bar's tip
    // when it is down (model_6). robot.json describes the robot with the bar stowed; with it down, the
    // flower mech's opening between these two is the intake, and the bar tip is the robot's front.
    static final double FRAME_FRONT_IN = 9.62;
    static final double FLOWER_BAR_TIP_IN = 14.19;
    // Drawing only. The CAD has the bar DOWN (collect). PLACEHOLDER (CARRIED OVER): STOWED is drawn
    // 104 deg up, folded back with its tip inside the frame, and positions in between scale from
    // DOWN to STOWED, whichever way the servo numbers run.
    static final double FLOWER_BAR_STOWED_RAISE_RAD = Math.toRadians(90.0) * 0.75 / 0.65;
    static final double NECTAR_AXLE_FORWARD_IN = -5.6115, NECTAR_AXLE_UP_IN = 11.5365;
    // APPROX: the ball rides under the wheel toward the front, so the wheel's underside moves
    // forward: positive rpm turns it negatively about the robot's left (+y) axis. Drawing only.
    static final double FLYWHEEL_SPIN_SIGN = -1.0;
    /** Load each pollen aboard puts on both intake motors (a resisting torque fraction).
     *  PLACEHOLDER: 0.07, so a full robot reads clearly below MAINHORS26's 2100 ticks/s loaded
     *  threshold (1960) as its loaded robot did, and 1-3 pollen still read as 1-3. */
    static final double INTAKE_LOAD_PER_PIECE = 0.07;
    /** For this long after a tip, a pollen landing in the cell that tipped still goes in (it has only
     *  just started to swing) and spills with it. PLACEHOLDER: the hive swings for about 4 s (DSim). */
    static final double TIP_CATCH_S = 0.5;
    /** Drawing only (rule mode): a tip swings the drawn hive from one stop to the other in this long.
     *  APPROX: DSim's swing, about 4 s. */
    static final double HIVE_SWING_S = 4.0;
    /** Drawing only: the hive model's axle height, MEASURED FROM CAD (AdvantageScope's field model,
     *  its two F608ZZ bearings; advantagescope/tools/build_hive_assets.py pivots the model there). */
    static final double HIVE_MODEL_AXLE_Z_IN = 43.95;
    /** A pollen gate servo position nearer MechanismConstants' OPEN than its CLOSED: open, either
     *  way round the two numbers are. */
    static boolean pollenGateOpenAt(double position) {
        return Math.abs(position - org.firstinspires.ftc.teamcode.subsystems.MechanismConstants.POLLEN_GATE_OPEN)
                < Math.abs(position - org.firstinspires.ftc.teamcode.subsystems.MechanismConstants.POLLEN_GATE_CLOSED);
    }

    private final MatchRobot sim;
    private final boolean red;
    private boolean gateWasCommandedOpen;
    private final List<String> barUpIntoFlower = new ArrayList<>();
    private final List<String> intakePowerWrong = new ArrayList<>();
    private int feedTicks;
    private double[] lastIntakePowers = {0.0, 0.0};
    private final List<String> offSpotGateOpens = new ArrayList<>();
    private final List<String> offSpotLaunches = new ArrayList<>();
    private final Json field;
    private final Json robotJson;
    private boolean otherUpIsNorth;               // the other alliance's hive at kickoff
    private final double robotLength, robotWidth, robotHeight;
    private final double corForward, corLeft; // where the turning centre sits in the box (robot.json)
    private final double mouthOffsetX, mouthOffsetY, mouthHalfWidth, mouthHalfDepth;   // robot.json: the bar-stowed intake
    private double barMouthOffsetX, barMouthHalfDepth;   // the flower mech's opening, the bar down
    /** Where the robot may shoot from, judged from its true pose; null = V1's auto/ShootingPose. */
    private java.util.function.Predicate<com.pedropathing.math.Pose> scoringSpot;
    /** The flower pickups (this alliance's poses) the bar-down check watches; null = V1's north pickup. */
    private List<com.pedropathing.math.Pose> flowerPickups;
    private final int[] tipTable;

    private final List<double[]> loosePollen = new ArrayList<>();   // {x, y, r}
    private final List<Flower> flowers = new ArrayList<>();
    private final List<double[]> boxes = new ArrayList<>();         // {minX, maxX, minY, maxY}
    private final List<String> boxNames = new ArrayList<>();
    private final List<double[]> struts = new ArrayList<>();        // {x0,y0,z0,x1,y1,z1,r}
    private final List<String> strutNames = new ArrayList<>();

    private final double hiveX;
    private boolean upIsNorth;
    private final double fieldHalfIn;     // the walls' inside faces, from the field file's sizeIn
    private double drawnHiveRad = Double.NaN;   // rule mode: the hive as drawn, swinging toward its stop
    /** Drawing only: how often the driven path (Auto/DrivenPath) gains a point. SET BY HAND. */
    static final double TRAIL_EVERY_S = 0.25;
    private final List<Pose2d> trail = new ArrayList<>();
    private double trailTimer = Double.POSITIVE_INFINITY;
    private final int[] cellPollen = new int[2];   // [south, north]
    private final int[] cellNectar = new int[2];

    private int held;
    private int launched, scored, missed, collected, tips;
    private double lastTipS = Double.NEGATIVE_INFINITY;
    private int lastTipCell = -1;
    private final List<Double> tipTimes = new ArrayList<>();
    private final List<String> contacts = new ArrayList<>();
    private double launchTimer, flowerTimer;
    private double driveIn, strafeIn;
    private double time;

    // ---- drawing only (AdvantageScope) ----
    static final double FLIGHT_S = 0.7;           // PLACEHOLDER: how long a drawn launch takes to drop into the cell
    static final double LAUNCH_HEIGHT_IN = 16.0;  // PLACEHOLDER: where the pollen leaves the robot
    static final double CELL_AIM_Z_IN = 59.5;     // SPEC: middle of the up-cell opening (field file)
    static final double GRAVITY_IN_PER_S2 = 386.09; // SPEC: g in in/s^2
    static final double BOUNCE = 0.45;            // PLACEHOLDER: drawn pollen keep this much speed off the floor
    static final double ROLL_DECAY_PER_S = 3.0;   // PLACEHOLDER: how fast a drawn pollen stops rolling
    static final double MISS_SPEED_IN_PER_S = 60.0; // PLACEHOLDER: a drawn miss's speed across the floor
    static final double MISS_RISE_IN_PER_S = 120.0; // PLACEHOLDER: a drawn miss's speed upward at launch
    static final double SPILL_SPEED_IN_PER_S = 25.0; // PLACEHOLDER: how fast a tipped cell throws its load out
    // Where the pollen aboard are drawn, robot frame: a line on the robot's floor from just behind
    // the intake back toward the shooter. PLACEHOLDER (drawing only): the hopper is not in the CAD
    // footprint numbers yet.
    static final double HELD_FIRST_FORWARD_IN = 3.0, HELD_SPACING_IN = 2.9, HELD_Z_IN = 3.5;
    private final List<Ball> balls = new ArrayList<>();
    /** Drawing only: where the drawn balls bounce off the walls (the field file's, set per match). */
    static double WALL_IN = 70.674;

    // ---- physics mode ----
    static final double POLLEN_RADIUS_IN = 1.4;   // SPEC (field file)
    static final int HOPPER_CAPACITY = org.firstinspires.ftc.teamcode.subsystems.MechanismConstants.HOPPER_CAPACITY;
    static final double MISS_AFTER_S = 2.5;       // a shot not seated this long after launch has missed
    private GamePieceTracker world;               // null: the rule-based launch above
    private TriggerVolume intakeMouth;            // physics mode: robot.json's mouth (bar stowed), robot frame
    private TriggerVolume barDownMouth;           // physics mode: the flower mech's opening, the bar down
    private boolean barStowedShape;               // physics mode: the robot's solid shape has the bar stowed
    private boolean barStowedNow;                 // both servos near STOWED this tick (the bar folded inside the frame)
    private boolean barDownNow;                   // both servos near DOWN this tick (the bar at the floor, collecting)
    private final java.util.Set<Integer> redNectar = new java.util.HashSet<>(), blueNectar = new java.util.HashSet<>();
    private static final java.util.Collection<String> POLLEN_ONLY = java.util.Collections.singletonList("pollen");
    private final List<double[]> shots = new ArrayList<>(); // {id, launch time, state: 0 flying, 1 scored, 2 missed}
    private int stop;                             // -1 south cell up, +1 north up
    private double swingStart = Double.NaN;
    private int otherStop;                        // the other alliance's hive, the same way
    private final List<Double> otherTipTimes = new ArrayList<>();
    private double prevX = Double.NaN, prevY;
    private double pollenSpinRad, nectarSpinRad, intakeSpinRad;

    public BiobuzzMatch(MatchRobot sim, Json field, Json robot, boolean red, int preload) {
        this.sim = sim;
        this.red = red;
        this.field = field;
        this.robotJson = robot;
        this.held = preload;
        Json fp = robot.get("footprint").get("expandedIn"); // the longest the robot gets (flower bar out)
        robotLength = fp.num("lengthIn");
        robotWidth = fp.num("widthIn");
        robotHeight = robot.get("heightIn").num("value");
        Json cor = robot.get("footprint").get("centreOfRotationIn");
        corForward = cor.num("xIn");
        corLeft = cor.num("yIn");
        Json mouth = robot.get("mouths").at(0);
        mouthOffsetX = mouth.get("offsetIn").num("xIn");
        mouthOffsetY = mouth.get("offsetIn").num("yIn");
        mouthHalfWidth = mouth.num("widthIn") / 2.0;
        mouthHalfDepth = mouth.num("depthIn") / 2.0;
        barMouthOffsetX = (FRAME_FRONT_IN + FLOWER_BAR_TIP_IN) / 2.0;
        barMouthHalfDepth = (FLOWER_BAR_TIP_IN - FRAME_FRONT_IN) / 2.0;

        Json table = field.get("rules").get("tipTable");
        tipTable = new int[table.size()];
        for (int i = 0; i < tipTable.length; i++) tipTable[i] = table.at(i).integer();

        String own = red ? "Red" : "Blue";
        double pivotX = 0;
        for (Json e : field.get("elements").items()) {
            String id = e.str("id");
            String kind = e.optText("kind", "");
            if (kind.equals("pollen") && id.startsWith("garden" + own)) {
                loosePollen.add(new double[] {e.num("xIn"), e.num("yIn"), e.num("radiusIn")});
            } else if (kind.equals("container") && "flower".equals(e.optText("container", ""))) {
                Json opening = e.opt("retrieval") == null ? null : e.get("retrieval").opt("openingIn");
                flowers.add(new Flower(id, e.num("xIn"), e.num("yIn"), e.get("holds").size(),
                        opening == null ? 0.0 : opening.num("depthIn"), opening == null ? 0.0 : opening.num("widthIn")));
            } else if (id.equals("hive" + own)) {
                pivotX = e.get("pivotIn").num("xIn");
                upIsNorth = "NORTH".equals(e.str("upSide"));
                int nectar = e.get("holds").size();
                cellNectar[upIsNorth ? 1 : 0] = nectar; // the staged nectar sits in the up cell
            } else if (id.equals("hive" + (red ? "Blue" : "Red"))) {
                otherUpIsNorth = "NORTH".equals(e.str("upSide"));
            }
        }
        hiveX = pivotX;
        fieldHalfIn = field.get("sizeIn").num("xIn") / 2.0;
        WALL_IN = fieldHalfIn;

        for (Json o : field.get("obstacles").items()) {
            String id = o.str("id");
            if ("box".equals(o.str("kind")) && o.num("minZIn") < robotHeight) {
                boxes.add(new double[] {o.num("minXIn"), o.num("maxXIn"), o.num("minYIn"), o.num("maxYIn")});
                boxNames.add(id);
            } else if ("strut".equals(o.str("kind"))) {
                Json a = o.get("fromIn");
                Json b = o.get("toIn");
                struts.add(new double[] {a.num("xIn"), a.num("yIn"), a.num("zIn"), b.num("xIn"), b.num("yIn"),
                        b.num("zIn"), o.num("radiusIn")});
                strutNames.add(id);
            }
        }
        for (Flower f : flowers) {
            for (int i = 0; i < boxNames.size(); i++) {
                if (boxNames.get(i).equals(f.id + "Foot")) f.setFoot(boxes.get(i));
            }
        }
        // The flower bar cannot be pushed through the wall behind a flower's opening: a robot driving
        // for a pickup past it stops there, as on the field.
        sim.setBlocker(pose -> stopAtWalls(stopAtFlowerBack(pose)));
    }

    /**
     * The walls are solid: the robot pushed back so no footprint corner is past a wall's inside face
     * (a robot driving into a wall stops at it, as on the field). Any push is noted as a "wall"
     * contact, so pressing on a wall is never silent; a test decides when that is intended (the V2
     * auto's garden wall ride).
     */
    private double[] stopAtWalls(double[] pose) {
        double x = pose[0], y = pose[1], h = pose[2];
        double overX = 0, overY = 0;
        for (double[] c : corners(x, y, h)) {
            double ox = Math.abs(c[0]) - fieldHalfIn, oy = Math.abs(c[1]) - fieldHalfIn;
            if (ox > Math.abs(overX)) overX = Math.copySign(ox, c[0]);
            if (oy > Math.abs(overY)) overY = Math.copySign(oy, c[1]);
        }
        if (overX == 0 && overY == 0) return pose;
        note("wall");
        return new double[] {x - overX, y - overY, h};
    }

    /**
     * The flower bar's reach for another robot (V2): the frame front and the bar tip, inches ahead of
     * the drive centre with the bar down. Call before {@link #usePhysics()}.
     */
    public BiobuzzMatch flowerBarReach(double frameFrontIn, double barTipIn) {
        barMouthOffsetX = (frameFrontIn + barTipIn) / 2.0;
        barMouthHalfDepth = (barTipIn - frameFrontIn) / 2.0;
        return this;
    }

    /** Where this robot may shoot from (true pose), instead of V1's scoring spots. */
    public BiobuzzMatch scoringSpot(java.util.function.Predicate<com.pedropathing.math.Pose> spot) {
        scoringSpot = spot;
        return this;
    }

    /** The flower pickups (as this alliance sees them) where the bar must be down before driving in. */
    public BiobuzzMatch flowerPickups(List<com.pedropathing.math.Pose> pickups) {
        flowerPickups = pickups;
        return this;
    }

    /** The robot pushed back so its bar tip is no further than the back of any flower's opening. */
    private double[] stopAtFlowerBack(double[] pose) {
        double x = pose[0], y = pose[1], h = pose[2];
        double fwdX = Math.cos(h), fwdY = Math.sin(h);
        double down = sim.flowerBarDown();
        boolean barDown = Math.abs(sim.flowerLeftPosition() - down) < 0.05;
        double tip = barDown ? barMouthOffsetX + barMouthHalfDepth : mouthOffsetX + mouthHalfDepth;
        double[] out = pose;
        for (Flower f : flowers) {
            double mx = x + fwdX * tip - fwdY * mouthOffsetY, my = y + fwdY * tip + fwdX * mouthOffsetY;
            double past = f.pastBack(mx, my, fwdX, fwdY);
            if (past > 0) {
                x += f.inX * past;
                y += f.inY * past;
                out = new double[] {x, y, h};
            }
        }
        return out;
    }

    private int forcedMissFirst = Integer.MAX_VALUE, forcedMissLast = Integer.MIN_VALUE;

    /** Rule mode only: launches number first..last (1 = the first of the match) miss, whatever their
     *  aim, as shots that fall short on the real field. For testing what a route does when some
     *  pollen do not land. */
    public BiobuzzMatch missLaunches(int first, int last) {
        forcedMissFirst = first;
        forcedMissLast = last;
        return this;
    }

    /**
     * Launches become real balls in SimLoop's physics (see the class comment). Call before the
     * first step.
     */
    public BiobuzzMatch usePhysics() {
        // Capacity: the hopper's 4, or more for a demo that starts with more aboard.
        world = new GamePieceTracker(Math.max(HOPPER_CAPACITY, held), BiobuzzPhysicsWorld.world(field));
        world.setRobotShape(BiobuzzPhysicsWorld.robotShape(robotJson, barStowedShape));
        world.setBodyMotion(BiobuzzHive.bodyName(red), BiobuzzHive.angleWithUp(upIsNorth), 0.0);
        world.setBodyMotion(BiobuzzHive.bodyName(!red), BiobuzzHive.angleWithUp(otherUpIsNorth), 0.0);
        // Each hive's 3 staged nectar, in its up cell, before any pollen: with them the first tip takes
        // 3 pollen (the season table), as on the real field.
        for (int id : BiobuzzPhysicsWorld.stageNectar(world, red, upIsNorth)) (red ? redNectar : blueNectar).add(id);
        for (int id : BiobuzzPhysicsWorld.stageNectar(world, !red, otherUpIsNorth)) (red ? blueNectar : redNectar).add(id);
        stop = upIsNorth ? 1 : -1;
        otherStop = otherUpIsNorth ? 1 : -1;
        // The garden's pollen become real pieces on the floor (ids first, in field-file order, so a
        // replay picks them up in the same order), then the preloads.
        for (double[] p : loosePollen) world.addLoosePiece("pollen", p[0], p[1], p[2]);
        loosePollen.clear();
        for (int i = 0; i < held; i++) world.addHeldPiece("pollen", POLLEN_RADIUS_IN);
        intakeMouth = new TriggerVolume("intake", mouthOffsetX, mouthOffsetY, 2 * mouthHalfDepth, 2 * mouthHalfWidth);
        barDownMouth = new TriggerVolume("intakeBarDown", barMouthOffsetX, mouthOffsetY, 2 * barMouthHalfDepth,
                2 * mouthHalfWidth);
        return this;
    }

    /** One tick of the world, after the robot code and the plants. */
    public void step(double dt) {
        time += dt;
        trailTimer += dt;
        double x = sim.chassis().getX();
        double y = sim.chassis().getY();
        double h = sim.chassis().getHeading();
        double fwdX = Math.cos(h), fwdY = Math.sin(h);
        double vx = Double.isNaN(prevX) ? 0 : (x - prevX) / dt, vy = Double.isNaN(prevX) ? 0 : (y - prevY) / dt;
        prevX = x;
        prevY = y;
        boolean intakeIn = sim.intakeRunningIn();

        // Driving vs strafing, from the plant's robot-frame velocities.
        driveIn += Math.hypot(sim.chassis().getForwardVelocity(), sim.chassis().getLateralVelocity()) * dt;
        strafeIn += Math.abs(sim.chassis().getLateralVelocity()) * dt;

        // The bar and its side plates fold inside the frame when stowed (both servos near STOWED):
        // the contact footprint and, in physics, the robot's solid shape follow.
        double stowedPos = sim.flowerBarStowed();
        barStowedNow = Math.abs(sim.flowerLeftPosition() - stowedPos) < 0.05
                && Math.abs(sim.flowerRightPosition() - (1.0 - stowedPos)) < 0.05;
        double downPos = sim.flowerBarDown();
        barDownNow = Math.abs(sim.flowerLeftPosition() - downPos) < 0.05
                && Math.abs(sim.flowerRightPosition() - (1.0 - downPos)) < 0.05;

        // ---- intake: garden pollen under the mouth ----
        if (world != null) {
            if (barStowedNow != barStowedShape) {
                barStowedShape = barStowedNow;
                world.setRobotShape(BiobuzzPhysicsWorld.robotShape(robotJson, barStowedShape));
            }
            world.updateRobotPose(x, y, h);
            // AUTO is pollen only: a spilled nectar under the mouth is left where it is.
            int took = world.tryAcquire(barDownNow ? barDownMouth : intakeMouth, intakeIn && held < HOPPER_CAPACITY,
                    POLLEN_ONLY);
            collected += took;
            held = world.getHeldCount();
        } else if (intakeIn) {
            for (int i = loosePollen.size() - 1; i >= 0 && held < 4; i--) {
                if (mouthTouches(loosePollen.get(i), x, y, h)) {
                    loosePollen.remove(i);
                    held++;
                    collected++;
                }
            }
        }

        // ---- intake: flower retrieval opening ----
        Flower at = null;
        // Both servos really at DOWN. The right one is mounted mirrored (REVERSE), so its output is 1 - p.
        double down = sim.flowerBarDown();
        boolean barDown = Math.abs(sim.flowerLeftPosition() - down) < 0.05
                && Math.abs(sim.flowerRightPosition() - (1.0 - down)) < 0.05;
        if (intakeIn && held < 4 && barDown) {
            // The flower mech's opening, at the bar tip: only the bar down reaches a flower.
            double mx = x + fwdX * (barMouthOffsetX + barMouthHalfDepth) - fwdY * mouthOffsetY;
            double my = y + fwdY * (barMouthOffsetX + barMouthHalfDepth) + fwdX * mouthOffsetY;
            for (Flower f : flowers) {
                if (f.count > 0 && f.reachable(mx, my, fwdX, fwdY)) at = f;
            }
        }
        if (at != null) {
            flowerTimer += dt;
            while (flowerTimer >= FLOWER_S_PER_PIECE && at.count > 0 && held < 4) {
                flowerTimer -= FLOWER_S_PER_PIECE;
                at.count--;
                held++;
                collected++;
                if (world != null) world.addHeldPiece("pollen", POLLEN_RADIUS_IN);
            }
        } else {
            flowerTimer = 0;
        }

        // ---- the flower bar is down before the robot drives in to the flower ----
        List<com.pedropathing.math.Pose> picks = flowerPickups != null ? flowerPickups
                : java.util.Collections.singletonList(org.firstinspires.ftc.teamcode.auto.AutoPoses.of(
                        red ? org.firstinspires.ftc.teamcode.aim.Alliance.RED : org.firstinspires.ftc.teamcode.aim.Alliance.BLUE,
                        org.firstinspires.ftc.teamcode.auto.AutoPoses.FLOWER_NORTH_PICKUP));
        for (com.pedropathing.math.Pose pick : picks) {
            double dx = pick.x() - x, dy = pick.y() - y, dist = Math.hypot(dx, dy);
            double towardIn = dist > 1e-6 ? (vx * dx + vy * dy) / dist : 0;   // in/s toward the pickup
            double bar = sim.flowerLeftPosition();
            double facingErr = Math.abs(Math.IEEEremainder(h - pick.heading(), 2 * Math.PI));
            // Facing the flower (the intake runs all AUTO, so running in no longer marks the drive in), within
            // 8 in of the pickup: past the approach point (10.9 in out) by more than the 1.5 in the arrival
            // there overshoots, so only the drive in itself is judged, not a leg that passes the flower.
            if (facingErr < FLOWER_FACING_RAD && dist < 8.0 && towardIn > 2.0
                    && Math.abs(bar - sim.flowerBarDown()) > 0.02
                    && barUpIntoFlower.size() < 5) {
                barUpIntoFlower.add(String.format(java.util.Locale.ROOT,
                        "t=%.2f %.1f in from the pickup, moving in at %.1f in/s, facing %.0f deg off, bar at %.2f", time, dist, towardIn,
                        Math.toDegrees(facingErr), bar));
            }
        }

        // ---- launches ----
        // The gate may only be told to open, and a ball may only leave, at a scoring spot
        // (auto/ShootingPose), judged from where the robot really is.
        boolean atSpot = scoringSpot != null ? scoringSpot.test(new com.pedropathing.math.Pose(x, y, h))
                : org.firstinspires.ftc.teamcode.auto.ShootingPose.at(
                red ? org.firstinspires.ftc.teamcode.aim.Alliance.RED : org.firstinspires.ftc.teamcode.aim.Alliance.BLUE,
                new com.pedropathing.math.Pose(x, y, h));
        boolean gateCommandedOpen = sim.gateCommandedOpen();
        if (gateCommandedOpen && !gateWasCommandedOpen && !atSpot) {
            offSpotGateOpens.add(String.format(java.util.Locale.ROOT, "t=%.2f gate opened at (%.1f, %.1f, %.0f deg)",
                    time, x, y, Math.toDegrees(h)));
        }
        gateWasCommandedOpen = gateCommandedOpen;
        boolean gateOpen = sim.gateReallyOpen();
        boolean feeding = gateOpen && intakeIn && sim.pollenShooterRpm() >= LAUNCH_MIN_RPM && held > 0;
        // Each intake motor's power, every tick: with the pollen gate open (commanded and really) both
        // feed at AUTO_FEED_POWER, stopped included; with it shut, a running intake is at AUTO_INTAKE_POWER.
        {
            double[] powers = sim.intakePowers();
            double pl = powers[0], pr = powers[powers.length - 1];
            if (time <= END_OF_AUTO_CHECK_S) lastIntakePowers = new double[] {pl, pr};
            double feedP = sim.autoIntakePowers()[0];
            double carryP = sim.autoIntakePowers()[1];
            String wrong = null;
            if (gateCommandedOpen && gateOpen) {
                feedTicks++;
                if (Math.abs(pl - feedP) > 1e-9 || Math.abs(pr - feedP) > 1e-9) wrong = "gate open";
            } else if (!gateCommandedOpen && !gateOpen && (Math.abs(pl) > 1e-9 || Math.abs(pr) > 1e-9)) {
                if (Math.abs(pl - carryP) > 1e-9 || Math.abs(pr - carryP) > 1e-9) wrong = "gate shut";
            }
            if (wrong != null && intakePowerWrong.size() < 5) {
                intakePowerWrong.add(String.format(java.util.Locale.ROOT, "t=%.2f %s: intakeLeft %.2f intakeRight %.2f",
                        time, wrong, pl, pr));
            }
        }
        if (feeding) {
            launchTimer += dt;
            while (launchTimer >= LAUNCH_S_PER_PIECE && held > 0) {
                launchTimer -= LAUNCH_S_PER_PIECE;
                held--;
                launched++;
                if (!atSpot) {
                    offSpotLaunches.add(String.format(java.util.Locale.ROOT, "t=%.2f launched at (%.1f, %.1f, %.0f deg)",
                            time, x, y, Math.toDegrees(h)));
                }
                if (world != null) {
                    double[] l = sim.pollenLaunch(x, y, h, vx, vy);
                    int id = world.nextHeldPieceId();
                    world.launch(id, "shot", l[0], l[1], l[2], l[3], l[4], l[5]);
                    shots.add(new double[] {id, time, 0});
                } else if (launched >= forcedMissFirst && launched <= forcedMissLast) {
                    // A test's forced miss (missLaunches): a shot that would have scored falls short.
                    missed++;
                    balls.add(Ball.loose(x, y, LAUNCH_HEIGHT_IN, MISS_SPEED_IN_PER_S * Math.cos(h),
                            MISS_SPEED_IN_PER_S * Math.sin(h), MISS_RISE_IN_PER_S));
                    missLog.add(String.format(java.util.Locale.ROOT, "t=%.2f launch %d forced to miss", time, launched));
                } else if (launchIsLegal(x, y, sim.aimHeading(h))) {
                    // On its way to the up cell; it counts when it lands (landed(), FLIGHT_S later).
                    int up = upIsNorth ? 1 : 0;
                    double cellY = (upIsNorth ? 1 : -1) * FieldFace.OUTER_FACE_IN / 2.0;
                    balls.add(Ball.toCell(time, x, y, hiveX, cellY, up));
                } else {
                    missed++;
                    balls.add(Ball.loose(x, y, LAUNCH_HEIGHT_IN, MISS_SPEED_IN_PER_S * Math.cos(h),
                            MISS_SPEED_IN_PER_S * Math.sin(h), MISS_RISE_IN_PER_S));
                    missLog.add(String.format(java.util.Locale.ROOT, "t=%.2f x=%.1f y=%.1f h=%.1fdeg (%s)",
                            time, x, y, Math.toDegrees(h), missReason(x, y, sim.aimHeading(h))));
                }
            }
        } else {
            launchTimer = 0;
        }

        if (world != null) stepPhysics(dt);
        for (Ball b : balls) b.advance(dt, time);
        for (int i = 0; i < balls.size(); i++) {
            Ball b = balls.get(i);
            if (b.cell >= 0 && time - b.t0 >= FLIGHT_S) {
                balls.remove(i--);
                landed(b.cell);
            }
        }

        pollenSpinRad = (pollenSpinRad + sim.pollenShooterRpm() * 2 * Math.PI / 60.0 * dt) % (2 * Math.PI);
        nectarSpinRad = (nectarSpinRad + sim.nectarShooterRpm() * 2 * Math.PI / 60.0 * dt) % (2 * Math.PI);
        // Intake in (positive power) turns each roller's underside backward: positive about +y.
        intakeSpinRad = (intakeSpinRad + sim.intakeVelocityTicksPerS() / INTAKE_TICKS_PER_REV * 2 * Math.PI * dt)
                % (2 * Math.PI);

        checkContacts(x, y, h, intakeIn);

        // The pollen really aboard press on the intake rollers: running inward, both motors slow
        // (the robot's IntakeLoadSensor reads this through their encoders). Applied next tick.
        double load = intakeIn ? -INTAKE_LOAD_PER_PIECE * held : 0.0;
        sim.setIntakeLoad(load);

        logField(x, y, h);
        Logger.recordOutput("Match/held", held);
        Logger.recordOutput("Match/launched", launched);
        Logger.recordOutput("Match/scored", scored);
        Logger.recordOutput("Match/missed", missed);
        Logger.recordOutput("Match/tips", tips);
        Logger.recordOutput("Match/upCellNorth", upIsNorth);
        // AdvantageScope's hives are fixed field art and never tip, so mark the cell that is really
        // up: a pose at its opening (draw it as Axes or a Cone), which moves when the hive tips.
        // The alliance's hive, turned about its axle, for the tipping-hive field and the "Hive (Red)" /
        // "Hive (Blue)" models (advantagescope/tools/build_hive_assets.py). Physics mode: the hive's
        // real angle. Rule mode: it swings to the up cell's stop over HIVE_SWING_S after a tip.
        double hiveRad;
        if (world != null) {
            hiveRad = world.getBodyAngleRad(BiobuzzHive.bodyName(red));
        } else {
            double target = BiobuzzHive.angleWithUp(upIsNorth);
            if (Double.isNaN(drawnHiveRad)) drawnHiveRad = target;
            double step = 2 * BiobuzzHive.TILT_RAD / HIVE_SWING_S * dt;
            drawnHiveRad += Math.max(-step, Math.min(step, target - drawnHiveRad));
            hiveRad = drawnHiveRad;
        }
        Logger.recordOutput("Field/HiveModel", Pose3d.struct,
                AdvantageScopeFrame.hive(hiveX, HIVE_MODEL_AXLE_Z_IN, hiveRad));
        // Both hives by alliance, for the tipping-hive field (it has neither): the other one is the
        // physics body in physics mode, and stays on its kickoff stop in rule mode (no one scores in it).
        double otherRad = world != null ? world.getBodyAngleRad(BiobuzzHive.bodyName(!red))
                : BiobuzzHive.angleWithUp(otherUpIsNorth);
        Pose3d own = AdvantageScopeFrame.hive(hiveX, HIVE_MODEL_AXLE_Z_IN, hiveRad);
        Pose3d other = AdvantageScopeFrame.hive(-hiveX, HIVE_MODEL_AXLE_Z_IN, otherRad);
        Logger.recordOutput("Field/HiveModelRed", Pose3d.struct, red ? own : other);
        Logger.recordOutput("Field/HiveModelBlue", Pose3d.struct, red ? other : own);
        Logger.recordOutput("Field/UpCell", Pose3d.struct, AdvantageScopeFrame.piece(hiveX,
                (upIsNorth ? 1 : -1) * FieldFace.OUTER_FACE_IN / 2.0, CELL_AIM_Z_IN));
        Logger.recordOutput("Truth/xIn", x);
        Logger.recordOutput("Truth/yIn", y);
        Logger.recordOutput("Truth/headingRad", h);
        Logger.recordOutput("Shooter/pollenRpm", sim.pollenShooterRpm());
        Logger.recordOutput("Gate/pollenOpen", sim.gateReallyOpen());
        Logger.recordOutput("FlowerBar/position", sim.flowerLeftPosition());
        Logger.recordOutput("Intake/power", sim.intakePowers()[0]);
    }

    private void stepPhysics(double dt) {
        world.advance(dt);
        String hive = BiobuzzHive.bodyName(red);
        for (double[] s : shots) {
            if (s[2] != 0) continue;
            GamePiece p = world.getPiece((int) s[0]);
            String cell = p.getSeatedCellName();
            if (cell != null && cell.startsWith(hive)) {
                s[2] = 1;
                scored++;
            } else if (time - s[1] > MISS_AFTER_S) {
                s[2] = 2;
                missed++;
                missLog.add(String.format(java.util.Locale.ROOT, "t=%.2f launched, not seated; at (%.1f, %.1f, %.1f)",
                        s[1], p.getFieldXInches(), p.getFieldYInches(), p.getFieldZInches()));
            }
        }
        // A tip: the hive leaves its stop and reaches the other one.
        double a = world.getBodyAngleRad(hive), tilt = BiobuzzHive.TILT_RAD, eps = Math.toRadians(1.0);
        if (Math.abs(a - stop * tilt) > Math.toRadians(2.0)) {
            if (Double.isNaN(swingStart)) swingStart = time;
        } else {
            swingStart = Double.NaN;
        }
        if (Math.abs(a + stop * tilt) < eps) {
            tips++;
            tipTimes.add(Double.isNaN(swingStart) ? time : swingStart);
            stop = -stop;
            upIsNorth = stop > 0;
            swingStart = Double.NaN;
        }
        Logger.recordOutput("Match/hiveAngleDeg", Math.toDegrees(a));
        Logger.recordOutput("Field/Hive", Pose3d.struct, AdvantageScopeFrame.hive(hiveX, BiobuzzHive.AXLE_Z_IN, a));
        // The other alliance's hive is a physics body too: it tips when its own load says so.
        double b = world.getBodyAngleRad(BiobuzzHive.bodyName(!red));
        if (Math.abs(b + otherStop * tilt) < eps) {
            otherTipTimes.add(time);
            otherStop = -otherStop;
        }
        Logger.recordOutput("Match/otherHiveAngleDeg", Math.toDegrees(b));
    }

    /** When the other alliance's hive tipped (physics mode). */
    public List<Double> otherTipTimes() {
        return otherTipTimes;
    }

    /** For a focused test: a loose pollen on the floor at (x, y), in either mode. Call before the first step. */
    void addLoosePollen(double x, double y) {
        if (world != null) world.addLoosePiece("pollen", x, y, POLLEN_RADIUS_IN);
        else loosePollen.add(new double[] {x, y, POLLEN_RADIUS_IN});
    }

    /** Physics mode: every piece SimLoop tracks (pollen and nectar, aboard or not). */
    public List<GamePiece> allPieces() {
        return world == null ? new ArrayList<>() : new ArrayList<>(world.getPieces());
    }

    /** Physics mode: {own hive, other hive} angles now, degrees. */
    public double[] hiveAnglesDeg() {
        return world == null ? new double[0] : new double[] {Math.toDegrees(world.getBodyAngleRad(BiobuzzHive.bodyName(red))),
                Math.toDegrees(world.getBodyAngleRad(BiobuzzHive.bodyName(!red)))};
    }

    /** Physics mode: every pollen on the field (on the floor, in flight, in a cell), not the ones aboard. */
    public List<GamePiece> fieldPieces() {
        List<GamePiece> out = new ArrayList<>();
        if (world != null) {
            for (GamePiece p : world.getPieces()) {
                if (!p.isHeld() && p.isVisibleOnField() && "pollen".equals(p.getKind())) out.add(p);
            }
        }
        return out;
    }

    /** The pollen poses in the last frame of a log that has Field/Pollen, field frame inches {x, y, z}. */
    static List<double[]> lastLoggedPollenIn(java.nio.file.Path rlog) throws java.io.IOException {
        List<java.util.Map<String, String>> frames = org.horizon36596.simloop.sim.RlogDecodedCompare.decode(rlog);
        for (int i = frames.size() - 1; i >= 0; i--) {
            for (java.util.Map.Entry<String, String> e : frames.get(i).entrySet()) {
                if (!e.getKey().endsWith("RealOutputs/Field/Pollen")) continue;
                // The struct array decodes as its raw bytes: 7 little-endian doubles a Pose3d
                // (translation x, y, z in metres, then the rotation quaternion), AdvantageScope's frame.
                String[] parts = e.getValue().replaceAll("[\\[\\] ]", "").split(",");
                java.nio.ByteBuffer buf = java.nio.ByteBuffer.allocate(parts.length).order(java.nio.ByteOrder.LITTLE_ENDIAN);
                for (String part : parts) if (!part.isEmpty()) buf.put((byte) Integer.parseInt(part));
                buf.flip();
                List<double[]> out = new ArrayList<>();
                while (buf.remaining() >= 56) {
                    double ax = buf.getDouble(), ay = buf.getDouble(), az = buf.getDouble();
                    for (int k = 0; k < 4; k++) buf.getDouble();
                    // AdvantageScope (X, Y) is our (-y, x): ours x = Y, y = -X.
                    out.add(new double[] {ay / AdvantageScopeFrame.M_PER_IN, -ax / AdvantageScopeFrame.M_PER_IN,
                            az / AdvantageScopeFrame.M_PER_IN});
                }
                return out;
            }
        }
        throw new IllegalStateException("no Field/Pollen in " + rlog);
    }

    /** Every ball launched in physics mode, in flight, seated or on the floor (empty otherwise). */
    public List<GamePiece> shotPieces() {
        // One entry per ball: a spilled ball the intake took again and fired twice is still one ball.
        java.util.Set<Integer> ids = new java.util.LinkedHashSet<>();
        for (double[] s : shots) ids.add((int) s[0]);
        List<GamePiece> out = new ArrayList<>();
        if (world != null) for (int id : ids) out.add(world.getPiece(id));
        return out;
    }

    public boolean physics() {
        return world != null;
    }

    private final List<String> missLog = new ArrayList<>();

    public List<String> missLog() { return missLog; }

    private String missReason(double x, double y, double h) {
        boolean ownHalf = red ? x < 0 : x > 0;
        double face = FieldFace.OUTER_FACE_IN;
        boolean outboard = upIsNorth ? y > face : y < -face;
        double cellY = (upIsNorth ? 1 : -1) * face / 2.0;
        double bearing = Math.atan2(cellY - y, hiveX - x);
        double off = Math.toDegrees(Math.abs(Math.atan2(Math.sin(bearing - h), Math.cos(bearing - h))));
        return (ownHalf ? "" : "not own half; ") + (outboard ? "" : "not outboard of the up cell; ")
                + String.format(java.util.Locale.ROOT, "%.1f deg off the cell", off);
    }

    /**
     * A pollen launched at a cell lands in it. In the up cell it counts, and the cell tips once its
     * load reaches the tip table's entry. In a cell that tipped within TIP_CATCH_S it still goes in
     * and spills with the load; otherwise the cell has swung away and it misses.
     */
    private void landed(int cell) {
        int up = upIsNorth ? 1 : 0;
        if (cell == up) {
            cellPollen[up]++;
            scored++;
            int need = tipTable[Math.min(cellNectar[up], tipTable.length - 1)];
            if (cellPollen[up] >= need) {
                tips++;
                tipTimes.add(time);
                lastTipS = time;
                lastTipCell = up;
                spill(up, cellPollen[up]);
                cellPollen[up] = 0;
                cellNectar[up] = 0;
                upIsNorth = !upIsNorth;
            }
        } else if (cell == lastTipCell && time - lastTipS <= TIP_CATCH_S) {
            scored++;
            spill(cell, 1);
        } else {
            missed++;
            missLog.add(String.format(java.util.Locale.ROOT, "t=%.2f landed in the %s cell after it swung away",
                    time, cell == 1 ? "north" : "south"));
            spill(cell, 1);
        }
    }

    /** A tipped cell's load falls out of it, outboard on its own side, and bounces to rest. */
    private void spill(int cell, int count) {
        double side = cell == 1 ? 1 : -1;
        double cy = side * FieldFace.OUTER_FACE_IN / 2.0;
        for (int i = 0; i < count; i++) {
            double a = (i - (count - 1) / 2.0) * 0.18;
            double speed = SPILL_SPEED_IN_PER_S * (1 + 0.2 * (i % 3));
            balls.add(Ball.loose(hiveX + ((i % 2) * 3.0 - 1.5), cy + ((i / 2 % 2) * 3.0 - 1.5),
                    CELL_AIM_Z_IN - 4 + 3.0 * (i / 4), speed * Math.sin(a), side * speed * Math.cos(a), 10.0));
        }
    }

    /**
     * A drawn pollen: one flying into a cell (cell >= 0, gone once it arrives, when the cell draws
     * it), or a loose one (a miss or a spill) under gravity, bouncing off the floor and rolling to a
     * stop inside the walls. Drawing only.
     */
    private static final class Ball {
        double t0, x, y, z, vx, vy, vz;
        int cell = -1;
        boolean fresh = true;   // made this tick: it starts moving next tick, when it is dt old

        static Ball loose(double x, double y, double z, double vx, double vy, double vz) {
            Ball b = new Ball();
            b.x = x;
            b.y = y;
            b.z = z;
            b.vx = vx;
            b.vy = vy;
            b.vz = vz;
            return b;
        }

        /** A launch from (x, y) that drops into the cell opening at (x1, y1) after FLIGHT_S. */
        static Ball toCell(double t0, double x, double y, double x1, double y1, int cell) {
            double t = FLIGHT_S;
            Ball b = loose(x, y, LAUNCH_HEIGHT_IN, (x1 - x) / t, (y1 - y) / t,
                    (CELL_AIM_Z_IN - LAUNCH_HEIGHT_IN + 0.5 * GRAVITY_IN_PER_S2 * t * t) / t);
            b.t0 = t0;
            b.cell = cell;
            return b;
        }

        void advance(double dt, double time) {
            if (fresh) {
                fresh = false;
                return;
            }
            double r = POLLEN_RADIUS_IN, wall = WALL_IN - r;
            if (z > r || vz > 0) {
                // Exact for constant gravity over the tick, so a launch reaches the cell opening
                // after FLIGHT_S as toCell solved it.
                z += vz * dt - 0.5 * GRAVITY_IN_PER_S2 * dt * dt;
                vz -= GRAVITY_IN_PER_S2 * dt;
            }
            x += vx * dt;
            y += vy * dt;
            if (cell >= 0) return;
            if (z <= r) {
                z = r;
                if (vz < 0) {
                    vz = -vz * BOUNCE;
                    if (vz < 20) vz = 0;
                }
                double keep = Math.exp(-ROLL_DECAY_PER_S * dt);
                vx *= keep;
                vy *= keep;
            }
            if (Math.abs(x) > wall) {
                x = Math.copySign(wall, x);
                vx = -vx * BOUNCE;
            }
            if (Math.abs(y) > wall) {
                y = Math.copySign(wall, y);
                vy = -vy * BOUNCE;
            }
        }
    }

    private void logField(double x, double y, double h) {
        Logger.recordOutput("Field/Robot", Pose2d.struct, AdvantageScopeFrame.pose2d(x, y, h));
        // The path the robot really drove so far (draw it as a Trajectory beside Auto/PlannedRoute).
        if (trailTimer >= TRAIL_EVERY_S) {
            trailTimer = 0;
            trail.add(AdvantageScopeFrame.pose2d(x, y, h));
            Logger.recordOutput("Auto/DrivenPath", Pose2d.struct, trail.toArray(new Pose2d[0]));
        }
        Pose3d[] own = sim.robotComponents(pollenSpinRad);
        if (own != null) {
            Logger.recordOutput("Field/RobotComponents", own);
        } else {
            Pose3d[] components = robotComponents(pollenSpinRad, nectarSpinRad, intakeSpinRad,
                    flowerBarAngleRad(sim.flowerLeftPosition()));
            Logger.recordOutput("Field/RobotComponents", components);
            // The angles AdvantageScope is given, read back off the poses it draws (first intake axle, bar).
            Logger.recordOutput("Viz/intakeSpinDeg", Math.toDegrees(angleAboutY(components[2])));
            Logger.recordOutput("Viz/flowerBarDeg", Math.toDegrees(angleAboutY(components[components.length - 1])));
        }
        List<Pose3d> pieces = new ArrayList<>();
        for (double[] p : loosePollen) pieces.add(AdvantageScopeFrame.piece(p[0], p[1], p[2]));
        for (Flower f : flowers) {
            for (int i = 0; i < f.count; i++) pieces.add(AdvantageScopeFrame.piece(f.x, f.y, 1.6 + 2.9 * i));
        }
        for (int i = 0; i < held; i++) {
            double fwd = HELD_FIRST_FORWARD_IN - HELD_SPACING_IN * i;
            pieces.add(AdvantageScopeFrame.piece(x + fwd * Math.cos(h), y + fwd * Math.sin(h), HELD_Z_IN));
        }
        if (world != null) {
            // Every real ball not aboard: on the floor, in flight, in a hive cell.
            List<Pose3d> nectarRed = new ArrayList<>(), nectarBlue = new ArrayList<>();
            for (GamePiece p : world.getPieces()) {
                if (p.isHeld() || !p.isVisibleOnField()) continue;
                if ("nectar".equals(p.getKind())) {
                    (redNectar.contains(p.getId()) ? nectarRed : nectarBlue)
                            .add(AdvantageScopeFrame.piece(p.getFieldXInches(), p.getFieldYInches(), p.getFieldZInches()));
                    continue;
                }
                pieces.add(AdvantageScopeFrame.piece(p.getFieldXInches(), p.getFieldYInches(), p.getFieldZInches()));
            }
            pollenNow = toFieldInches(pieces);
            Logger.recordOutput("Field/Pollen", pieces.toArray(new Pose3d[0]));
            Logger.recordOutput("Field/NectarRed", nectarRed.toArray(new Pose3d[0]));
            Logger.recordOutput("Field/NectarBlue", nectarBlue.toArray(new Pose3d[0]));
            return;
        }
        for (Ball b : balls) pieces.add(AdvantageScopeFrame.piece(b.x, b.y, b.z));
        for (int c = 0; c < 2; c++) {
            double cy = (c == 1 ? 1 : -1) * FieldFace.OUTER_FACE_IN / 2.0;
            int shown = cellPollen[c];
            for (int i = 0; i < shown; i++) {
                pieces.add(AdvantageScopeFrame.piece(hiveX + ((i % 2) * 3.0 - 1.5), cy + ((i / 2 % 2) * 3.0 - 1.5),
                        CELL_AIM_Z_IN - 4 + 3.0 * (i / 4)));
            }
        }
        pollenNow = toFieldInches(pieces);
        Logger.recordOutput("Field/Pollen", pieces.toArray(new Pose3d[0]));
    }

    private List<double[]> pollenNow = new ArrayList<>();

    /** Every pollen drawn this tick (field frame inches {x, y, z}): on the field, aboard, flying, in a cell. */
    public List<double[]> pollenNow() {
        return pollenNow;
    }

    private static List<double[]> toFieldInches(List<Pose3d> pieces) {
        List<double[]> out = new ArrayList<>(pieces.size());
        // AdvantageScope (X, Y) is our (-y, x): ours x = Y, y = -X.
        for (Pose3d p : pieces) {
            out.add(new double[] {p.getY() / AdvantageScopeFrame.M_PER_IN, -p.getX() / AdvantageScopeFrame.M_PER_IN,
                    p.getZ() / AdvantageScopeFrame.M_PER_IN});
        }
        return out;
    }

    /**
     * The custom robot model's moving parts, in its components' order: model_0 pollen flywheel,
     * model_1 nectar flywheel, model_2..5 the intake's axles front to back, model_6 the flower bar.
     * Each is posed at its CAD joint, turned about the robot's +y.
     */
    static Pose3d[] robotComponents(double pollenSpinRad, double nectarSpinRad, double intakeSpinRad,
                                    double flowerBarRad) {
        Pose3d[] out = new Pose3d[3 + INTAKE_AXLES_IN.length];
        out[0] = AdvantageScopeFrame.robotFlywheel(POLLEN_AXLE_FORWARD_IN, POLLEN_AXLE_UP_IN,
                FLYWHEEL_SPIN_SIGN * pollenSpinRad);
        out[1] = AdvantageScopeFrame.robotFlywheel(NECTAR_AXLE_FORWARD_IN, NECTAR_AXLE_UP_IN,
                FLYWHEEL_SPIN_SIGN * nectarSpinRad);
        for (int i = 0; i < INTAKE_AXLES_IN.length; i++) {
            out[2 + i] = AdvantageScopeFrame.robotFlywheel(INTAKE_AXLES_IN[i][0], INTAKE_AXLES_IN[i][1], intakeSpinRad);
        }
        out[out.length - 1] = AdvantageScopeFrame.robotFlywheel(FLOWER_BAR_PIVOT_FORWARD_IN, FLOWER_BAR_PIVOT_UP_IN,
                flowerBarRad);
        return out;
    }

    /** A pose's turn about the robot's +y, in (-pi, pi]: where it carries the +x axis. */
    static double angleAboutY(Pose3d pose) {
        Translation3d x = new Translation3d(1, 0, 0).rotateBy(pose.getRotation());
        return Math.atan2(-x.getZ(), x.getX());
    }

    /**
     * The flower bar's angle from its CAD (down) pose, about the robot's +y: 0 at the servo's DOWN
     * position, negative raising it (the tip moves up), -FLOWER_BAR_STOWED_RAISE_RAD at STOWED.
     */
    static double flowerBarAngleRad(double servoPosition) {
        double down = org.firstinspires.ftc.teamcode.subsystems.MechanismConstants.FLOWER_BAR_DOWN;
        double stowed = org.firstinspires.ftc.teamcode.subsystems.MechanismConstants.FLOWER_BAR_STOWED;
        return -(servoPosition - down) / (stowed - down) * FLOWER_BAR_STOWED_RAISE_RAD;
    }

    private boolean launchIsLegal(double x, double y, double h) {
        return legalInto(x, y, h, upIsNorth);
    }

    /** A launch from (x, y, h) would go into the north (or south) cell, were it up. */
    private boolean legalInto(double x, double y, double h, boolean north) {
        boolean ownHalf = red ? x < 0 : x > 0;
        double face = FieldFace.OUTER_FACE_IN;
        boolean outboard = north ? y > face : y < -face;
        double cellY = (north ? 1 : -1) * face / 2.0;
        double bearing = Math.atan2(cellY - y, hiveX - x);
        double off = Math.abs(Math.atan2(Math.sin(bearing - h), Math.cos(bearing - h)));
        return ownHalf && outboard && Math.toDegrees(off) <= LAUNCH_CONE_DEG;
    }

    private boolean mouthTouches(double[] p, double x, double y, double h) {
        double dx = p[0] - x, dy = p[1] - y;
        double fwd = dx * Math.cos(h) + dy * Math.sin(h);
        double left = -dx * Math.sin(h) + dy * Math.cos(h);
        // A circle against the mouth's rectangle, as SimLoop's TriggerVolume tests it: a ball in a
        // corner must reach the mouth's corner, not just each of its sides.
        double ox = barDownNow ? barMouthOffsetX : mouthOffsetX, hd = barDownNow ? barMouthHalfDepth : mouthHalfDepth;
        double outFwd = Math.max(0, Math.abs(fwd - ox) - hd);
        double outLeft = Math.max(0, Math.abs(left - mouthOffsetY) - mouthHalfWidth);
        return Math.hypot(outFwd, outLeft) <= p[2];
    }

    // ------------------------------------------------------------------ contact

    private void checkContacts(double x, double y, double h, boolean intakeIn) {
        double[][] c = corners(x, y, h);
        for (double[] p : c) {
            if (Math.abs(p[0]) > fieldHalfIn + CONTACT_TOLERANCE_IN || Math.abs(p[1]) > fieldHalfIn + CONTACT_TOLERANCE_IN) {
                note("wall");
                break;
            }
        }
        for (int i = 0; i < boxes.size(); i++) {
            double[] b = boxes.get(i);
            if (obbHitsBox(x, y, h, b)) {
                String name = boxNames.get(i);
                boolean intended = intakeIn && name.startsWith("flower") && name.endsWith("Foot");
                note(intended ? name + " (intended: collecting)" : name);
            }
        }
        for (int i = 0; i < struts.size(); i++) {
            double[] s = struts.get(i);
            for (int k = 0; k <= 8; k++) {
                double t = k / 8.0;
                double z = s[2] + t * (s[5] - s[2]);
                if (z > robotHeight) continue;
                double px = s[0] + t * (s[3] - s[0]);
                double py = s[1] + t * (s[4] - s[1]);
                if (pointInFootprint(px, py, x, y, h, s[6] - CONTACT_TOLERANCE_IN)) {
                    note(strutNames.get(i));
                    break;
                }
            }
        }
    }

    private void note(String what) {
        String entry = String.format(java.util.Locale.ROOT, "%s @%.2fs (x=%.1f y=%.1f h=%.0fdeg)", what, time,
                sim.chassis().getX(), sim.chassis().getY(), Math.toDegrees(sim.chassis().getHeading()));
        // One entry per obstacle per contiguous contact.
        if (contacts.isEmpty() || !contacts.get(contacts.size() - 1).startsWith(what + " @")
                || time - lastContactTime > 0.1) {
            contacts.add(entry);
        }
        lastContactTime = time;
    }

    private double lastContactTime = -1;

    /**
     * How far the solid robot reaches ahead of the drive centre now: the front roller with the bar
     * stowed (robot.json's box), the flower bar's tip (FLOWER_BAR_TIP_IN) when it is anywhere else.
     */
    private double frontIn() {
        double boxFront = -corForward + robotLength / 2;   // robot.json: the bar stowed, the front roller
        return barStowedNow ? boxFront : Math.max(boxFront, FLOWER_BAR_TIP_IN);
    }

    private double[][] corners(double x, double y, double h) {
        double back = -corForward - robotLength / 2, front = frontIn();
        double hl = (front - back) / 2, hw = robotWidth / 2;
        double c = Math.cos(h), s = Math.sin(h);
        // The box centre: the pose (the turning centre) moved to the middle of the solid robot.
        double mid = (front + back) / 2;
        x += mid * c + corLeft * s;
        y += mid * s - corLeft * c;
        double[][] out = new double[4][];
        int i = 0;
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sy = -1; sy <= 1; sy += 2) {
                double fx = sx * hl, fy = sy * hw;
                out[i++] = new double[] {x + fx * c - fy * s, y + fx * s + fy * c};
            }
        }
        return out;
    }

    private boolean pointInFootprint(double px, double py, double x, double y, double h, double grow) {
        double back = -corForward - robotLength / 2, front = frontIn();
        double dx = px - x, dy = py - y;
        double fwd = dx * Math.cos(h) + dy * Math.sin(h);
        double left = -dx * Math.sin(h) + dy * Math.cos(h) + corLeft;
        return fwd >= back - grow && fwd <= front + grow && Math.abs(left) <= robotWidth / 2 + grow;
    }

    /** Separating-axis test between the robot's footprint and an axis-aligned box, with tolerance. */
    private boolean obbHitsBox(double x, double y, double h, double[] b) {
        double tol = CONTACT_TOLERANCE_IN;
        double[][] rc = corners(x, y, h);
        double[][] bc = {{b[0], b[2]}, {b[1], b[2]}, {b[0], b[3]}, {b[1], b[3]}};
        double[][] axes = {{1, 0}, {0, 1}, {Math.cos(h), Math.sin(h)}, {-Math.sin(h), Math.cos(h)}};
        for (double[] a : axes) {
            double rMin = Double.MAX_VALUE, rMax = -Double.MAX_VALUE, bMin = Double.MAX_VALUE, bMax = -Double.MAX_VALUE;
            for (double[] p : rc) {
                double d = p[0] * a[0] + p[1] * a[1];
                rMin = Math.min(rMin, d);
                rMax = Math.max(rMax, d);
            }
            for (double[] p : bc) {
                double d = p[0] * a[0] + p[1] * a[1];
                bMin = Math.min(bMin, d);
                bMax = Math.max(bMax, d);
            }
            if (rMax < bMin + tol || bMax < rMin + tol) return false;
        }
        return true;
    }

    // ------------------------------------------------------------------ results

    /**
     * The robot's true pose at the end of a run, read back from its log ({x, y} inches, field
     * frame): the last frame that holds RealOutputs/Truth/xIn and yIn.
     */
    static double[] finalTruthXY(java.nio.file.Path rlog) throws java.io.IOException {
        List<java.util.Map<String, String>> frames = org.horizon36596.simloop.sim.RlogDecodedCompare.decode(rlog);
        for (int i = frames.size() - 1; i >= 0; i--) {
            String x = null, y = null;
            for (java.util.Map.Entry<String, String> e : frames.get(i).entrySet()) {
                if (e.getKey().endsWith("RealOutputs/Truth/xIn")) x = e.getValue();
                if (e.getKey().endsWith("RealOutputs/Truth/yIn")) y = e.getValue();
            }
            if (x != null && y != null) return new double[] {Double.parseDouble(x), Double.parseDouble(y)};
        }
        throw new IllegalStateException("no RealOutputs/Truth/xIn and yIn in " + rlog);
    }

    /** How far (inches) the run ended from the RED park spot, as seen by the alliance. */
    static double inchesFromPark(java.nio.file.Path rlog, boolean red) throws java.io.IOException {
        double[] xy = finalTruthXY(rlog);
        com.pedropathing.math.Pose park = org.firstinspires.ftc.teamcode.auto.AutoPoses.PARK;
        double s = red ? 1 : -1;
        return Math.hypot(xy[0] - s * park.x(), xy[1] - s * park.y());
    }

    public int held() { return held; }
    /** Ticks an intake motor was off its AUTO power (the first five): feed with the gate open, carry with it shut. */
    public List<String> intakePowerWrong() { return intakePowerWrong; }
    /** Both intake motors' power at END_OF_AUTO_CHECK_S (intakeLeft, intakeRight): parked, still in AUTO. */
    public double[] lastIntakePowers() { return lastIntakePowers.clone(); }
    /** Ticks the pollen gate was open (commanded and really). */
    public int feedTicks() { return feedTicks; }
    public int launched() { return launched; }
    /** Ticks the robot drove in toward the flower before the bar was down; should be none. */
    public List<String> barUpIntoFlower() { return barUpIntoFlower; }
    /** Each time the gate was told to open away from a scoring spot (ShootingPose); should be none. */
    public List<String> offSpotGateOpens() { return offSpotGateOpens; }
    /** Each ball that left the robot away from a scoring spot; should be none. */
    public List<String> offSpotLaunches() { return offSpotLaunches; }
    public int scored() { return scored; }
    public int missed() { return missed; }
    public int collected() { return collected; }
    public int tips() { return tips; }
    /** The alliance's up cell is the north one (it changes when the hive tips). */
    public boolean upCellNorth() { return upIsNorth; }
    public List<Double> tipTimes() { return tipTimes; }
    public List<String> contacts() { return contacts; }
    public double strafeFraction() { return driveIn <= 1e-9 ? 0 : strafeIn / driveIn; }
    public double drivenIn() { return driveIn; }

    /** Contacts other than the intended kind (pressing the intake to a flower to collect). */
    public List<String> unintendedContacts() {
        List<String> out = new ArrayList<>();
        for (String c : contacts) if (!c.contains("(intended")) out.add(c);
        return out;
    }

    /** The cell geometry Zenith's BIOBUZZ ledger uses (SPEC: FIRST field CAD). */
    static final class FieldFace {
        static final double OUTER_FACE_IN = 18.528;
    }

    /** A flower: its pollen column and the face of its foot the intake pulls from. */
    private final class Flower {
        final String id;
        final double x, y;
        int count;
        double openX, openY, inX, inY; // opening point and its inward-to-the-field normal
        final double openingDepthIn;   // how far the retrieval opening goes into the foot (field file, SPEC)
        final double openingWidthIn;   // the retrieval opening's width (field file, SPEC)

        Flower(String id, double x, double y, int count, double openingDepthIn, double openingWidthIn) {
            this.id = id;
            this.x = x;
            this.y = y;
            this.count = count;
            this.openingDepthIn = openingDepthIn;
            this.openingWidthIn = openingWidthIn;
        }

        void setFoot(double[] b) {
            // The retrieval opening is on the field side: the foot face farthest from the wall.
            if (Math.abs(x) > Math.abs(y)) {
                inX = -Math.signum(x);
                inY = 0;
                openX = x < 0 ? b[1] : b[0];
                openY = y;
            } else {
                inX = 0;
                inY = -Math.signum(y);
                openX = x;
                openY = y < 0 ? b[3] : b[2];
            }
        }

        /** How far, inches, a bar tip at (mx, my) facing this flower is past the back of the opening; 0 if not. */
        double pastBack(double mx, double my, double fwdX, double fwdY) {
            if (-(fwdX * inX + fwdY * inY) < Math.cos(Math.toRadians(FACING_CONE_DEG))) return 0;
            double dx = mx - openX, dy = my - openY;
            double across = Math.abs(dx * inY - dy * inX);
            if (across > Math.max(OPENING_REACH_IN, mouthHalfWidth - openingWidthIn / 2.0)) return 0;
            return Math.max(0, -(dx * inX + dy * inY) - openingDepthIn);
        }

        boolean reachable(double mx, double my, double fwdX, double fwdY) {
            // Inside the opening the mouth (robot.json, 13.2 in wide) still spans the whole opening while
            // it is off-centre by up to half its width less half the opening's.
            double acrossIn = Math.max(OPENING_REACH_IN, mouthHalfWidth - openingWidthIn / 2.0);
            return reachesOpening(openX, openY, inX, inY, openingDepthIn, acrossIn, mx, my, fwdX, fwdY);
        }
    }

    /**
     * Whether a bar tip at (mx, my), the robot facing (fwdX, fwdY), is at a flower's pollen. The opening's
     * face point is (openX, openY), (inX, inY) its unit normal out toward the field, and the opening goes
     * depthIn into the foot. Out on the field: within OPENING_REACH_IN of the face point. Past the face, a
     * tip inside the opening (no deeper than it goes, no further across than acrossIn) is at the pollen too.
     */
    static boolean reachesOpening(double openX, double openY, double inX, double inY, double depthIn, double acrossIn,
                                  double mx, double my, double fwdX, double fwdY) {
        boolean facing = -(fwdX * inX + fwdY * inY) >= Math.cos(Math.toRadians(FACING_CONE_DEG));
        double dx = mx - openX, dy = my - openY;
        double intoFoot = -(dx * inX + dy * inY);
        double across = Math.abs(dx * inY - dy * inX);
        if (intoFoot > 0) return facing && intoFoot <= depthIn && across <= acrossIn;
        return facing && Math.hypot(dx, dy) <= OPENING_REACH_IN;
    }
}
