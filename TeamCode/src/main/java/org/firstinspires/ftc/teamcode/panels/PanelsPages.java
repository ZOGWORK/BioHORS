package org.firstinspires.ftc.teamcode.panels;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.ShooterController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.teleop.VolleySequence;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/**
 * Everything the robot shows in Panels: four flat pages, {@link Shooter} on top, then {@link Shots},
 * {@link Switches} and {@link TurretHoodFlower}. Panels lists every class marked @Configurable as its
 * own drop-down, sorted by name, so ONLY the classes in this package are marked (PanelsPagesTest).
 *
 * The robot's numbers still live, with their history, in V2Constants, MechanismConstants and so on. A
 * page holds a copy, and {@link #sync()} keeps the two the same: a value typed into Panels goes to the
 * robot, and a value the code changed (the V2 Shooter Tuner's result) goes to the page. The robot calls
 * it when it is built and every loop.
 *
 * To put one more number on a page: add the field to the page and one line to LINKS.
 */
public final class PanelsPages {

    private PanelsPages() {
    }

    private static final class Link {
        final String codeName;
        final DoubleSupplier page, robot;
        final DoubleConsumer setPage, setRobot;
        final double atStart;
        double last;

        Link(String codeName, DoubleSupplier page, DoubleConsumer setPage, DoubleSupplier robot, DoubleConsumer setRobot) {
            this.codeName = codeName;
            this.page = page;
            this.setPage = setPage;
            this.robot = robot;
            this.setRobot = setRobot;
            this.atStart = robot.getAsDouble();
            this.last = atStart;
        }
    }

    private static final List<Link> LINKS = new ArrayList<>();
    /** The copy of the pages Panels itself edits: its own library's loader finds them. Only on the robot
     *  (Android calls its VM Dalvik): the sims load a new copy of the team's classes for every run, and
     *  would hand one run's numbers to the next. */
    private static final PanelsTwin TWIN = "Dalvik".equals(System.getProperty("java.vm.name"))
            ? new PanelsTwin(Configurable.class.getClassLoader(), Shooter.class, Shots.class, Switches.class, TurretHoodFlower.class)
            : new PanelsTwin(null);

    private static void number(String codeName, DoubleSupplier page, DoubleConsumer setPage, DoubleSupplier robot, DoubleConsumer setRobot) {
        LINKS.add(new Link(codeName, page, setPage, robot, setRobot));
    }

    private static double num(boolean b) {
        return b ? 1.0 : 0.0;
    }

    private static double reversed(DcMotorSimple.Direction d) {
        return num(d == DcMotorSimple.Direction.REVERSE);
    }

    private static DcMotorSimple.Direction direction(double reversed) {
        return reversed != 0.0 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    static {
        ShooterController.Config s = MechanismConstants.V2_SHOOTER;
        number("V2_SHOOTER.targetRpm", () -> Shooter.targetRpm, v -> Shooter.targetRpm = v, () -> s.targetRpm, v -> s.targetRpm = v);
        number("V2_SHOOTER.kF", () -> Shooter.kF, v -> Shooter.kF = v, () -> s.kF, v -> s.kF = v);
        number("V2_SHOOTER.kP", () -> Shooter.kP, v -> Shooter.kP = v, () -> s.kP, v -> s.kP = v);
        number("V2_SHOOTER.kD", () -> Shooter.kD, v -> Shooter.kD = v, () -> s.kD, v -> s.kD = v);
        number("V2_SHOOTER.bangBangRpm", () -> Shooter.bangBangRpm, v -> Shooter.bangBangRpm = v,
                () -> s.bangBangRpm, v -> s.bangBangRpm = v);
        number("V2_SHOOTER.kS", () -> Shooter.kS, v -> Shooter.kS = v, () -> s.kS, v -> s.kS = v);
        number("SHOOTER_TWO_MOTORS (1 = true)", () -> num(Shooter.twoMotors), v -> Shooter.twoMotors = v != 0.0,
                () -> num(V2Constants.SHOOTER_TWO_MOTORS), v -> V2Constants.SHOOTER_TWO_MOTORS = v != 0.0);
        number("SHOOTER_2_POWER", () -> Shooter.shooter2Power, v -> Shooter.shooter2Power = v,
                () -> V2Constants.SHOOTER_2_POWER, v -> V2Constants.SHOOTER_2_POWER = v);
        number("SHOOTER_DIRECTION (1 = REVERSE)", () -> num(Shooter.shooterReversed), v -> Shooter.shooterReversed = v != 0.0,
                () -> reversed(V2Constants.SHOOTER_DIRECTION), v -> V2Constants.SHOOTER_DIRECTION = direction(v));
        number("SHOOTER_2_DIRECTION (1 = REVERSE)", () -> num(Shooter.shooter2Reversed), v -> Shooter.shooter2Reversed = v != 0.0,
                () -> reversed(V2Constants.SHOOTER_2_DIRECTION), v -> V2Constants.SHOOTER_2_DIRECTION = direction(v));

        number("BOOST_RPM_PER_SHOT", () -> Shots.boostRpmPerShot, v -> Shots.boostRpmPerShot = v,
                () -> VolleySequence.BOOST_RPM_PER_SHOT, v -> VolleySequence.BOOST_RPM_PER_SHOT = v);
        number("BOOST_MAX_RPM", () -> Shots.boostMaxRpm, v -> Shots.boostMaxRpm = v,
                () -> VolleySequence.BOOST_MAX_RPM, v -> VolleySequence.BOOST_MAX_RPM = v);
        number("BOOST_SHOT_SPACING_S", () -> Shots.boostSpacingS, v -> Shots.boostSpacingS = v,
                () -> VolleySequence.BOOST_SHOT_SPACING_S, v -> VolleySequence.BOOST_SHOT_SPACING_S = v);
        number("FIRE_WINDOW_S", () -> Shots.fireSeconds, v -> Shots.fireSeconds = v,
                () -> VolleySequence.FIRE_WINDOW_S, v -> VolleySequence.FIRE_WINDOW_S = v);
        number("INTAKE_FEED_POWER", () -> Shots.intakeFeedPower, v -> Shots.intakeFeedPower = v,
                () -> V2Constants.INTAKE_FEED_POWER, v -> V2Constants.INTAKE_FEED_POWER = v);
        number("TRANSFER_FEED_POWER", () -> Shots.transferFeedPower, v -> Shots.transferFeedPower = v,
                () -> V2Constants.TRANSFER_FEED_POWER, v -> V2Constants.TRANSFER_FEED_POWER = v);
        number("GATE_OPEN", () -> Shots.gateOpen, v -> Shots.gateOpen = v,
                () -> V2Constants.GATE_OPEN, v -> V2Constants.GATE_OPEN = v);
        number("GATE_CLOSED", () -> Shots.gateClosed, v -> Shots.gateClosed = v,
                () -> V2Constants.GATE_CLOSED, v -> V2Constants.GATE_CLOSED = v);
        number("AUTO_SHOOTER_RPM", () -> Shots.autoRpm, v -> Shots.autoRpm = v,
                () -> V2Constants.AUTO_SHOOTER_RPM, v -> V2Constants.AUTO_SHOOTER_RPM = v);
        number("SHOOTER_IDLE_RPM", () -> Shots.idleRpm, v -> Shots.idleRpm = v,
                () -> V2Constants.SHOOTER_IDLE_RPM, v -> V2Constants.SHOOTER_IDLE_RPM = v);

        number("TRANSFER_SAVER_ENABLED (1 = true)", () -> num(Switches.transferSaver), v -> Switches.transferSaver = v != 0.0,
                () -> num(V2Constants.TRANSFER_SAVER_ENABLED), v -> V2Constants.TRANSFER_SAVER_ENABLED = v != 0.0);
        number("SHOOTER_ALWAYS_FULL (1 = true)", () -> num(Switches.shooterAlwaysFull), v -> Switches.shooterAlwaysFull = v != 0.0,
                () -> num(V2Constants.SHOOTER_ALWAYS_FULL), v -> V2Constants.SHOOTER_ALWAYS_FULL = v != 0.0);
        number("GATE_TOGGLE_ON_B (1 = true)", () -> num(Switches.gateOnB), v -> Switches.gateOnB = v != 0.0,
                () -> num(V2Constants.GATE_TOGGLE_ON_B), v -> V2Constants.GATE_TOGGLE_ON_B = v != 0.0);
        number("SHOT_TABLE_ENABLED (1 = true)", () -> num(Switches.shotTable), v -> Switches.shotTable = v != 0.0,
                () -> num(V2Constants.SHOT_TABLE_ENABLED), v -> V2Constants.SHOT_TABLE_ENABLED = v != 0.0);
        number("SERVO_PROFILES_ENABLED (1 = true)", () -> num(Switches.servoProfiles), v -> Switches.servoProfiles = v != 0.0,
                () -> num(V2Constants.SERVO_PROFILES_ENABLED), v -> V2Constants.SERVO_PROFILES_ENABLED = v != 0.0);
        number("AIM_TOWARD_OPENING_IN", () -> Switches.aimTowardOpeningIn, v -> Switches.aimTowardOpeningIn = v,
                () -> FieldTargets.AIM_TOWARD_OPENING_IN, v -> FieldTargets.AIM_TOWARD_OPENING_IN = v);

        number("Y_NEEDS_HIVE (1 = true)", () -> num(Switches.yNeedsHive), v -> Switches.yNeedsHive = v != 0.0,
                () -> num(V2Constants.Y_NEEDS_HIVE), v -> V2Constants.Y_NEEDS_HIVE = v != 0.0);
        number("TELEOP_RPM_OFFSET", () -> Switches.rpmOffset, v -> Switches.rpmOffset = v,
                () -> V2Constants.TELEOP_RPM_OFFSET, v -> V2Constants.TELEOP_RPM_OFFSET = v);
        number("FAR_SHOT_FEED (1 = true)", () -> num(Switches.farShotFeed), v -> Switches.farShotFeed = v != 0.0,
                () -> num(V2Constants.FAR_SHOT_FEED), v -> V2Constants.FAR_SHOT_FEED = v != 0.0);

        number("SERVO_RANGE_DEG", () -> TurretHoodFlower.turretServoTravelDeg, v -> TurretHoodFlower.turretServoTravelDeg = v,
                () -> V2Constants.SERVO_RANGE_DEG, v -> V2Constants.SERVO_RANGE_DEG = v);
        number("TURRET_MIN_DEG", () -> TurretHoodFlower.turretRightLimitDeg, v -> TurretHoodFlower.turretRightLimitDeg = v,
                () -> V2Constants.TURRET_MIN_DEG, v -> V2Constants.TURRET_MIN_DEG = v);
        number("TURRET_MAX_DEG", () -> TurretHoodFlower.turretLeftLimitDeg, v -> TurretHoodFlower.turretLeftLimitDeg = v,
                () -> V2Constants.TURRET_MAX_DEG, v -> V2Constants.TURRET_MAX_DEG = v);
        number("HOOD_POS_AT_15", () -> TurretHoodFlower.hoodPositionAt15Deg, v -> TurretHoodFlower.hoodPositionAt15Deg = v,
                () -> V2Constants.HOOD_POS_AT_15, v -> V2Constants.HOOD_POS_AT_15 = v);
        number("HOOD_POS_AT_25", () -> TurretHoodFlower.hoodPositionAt25Deg, v -> TurretHoodFlower.hoodPositionAt25Deg = v,
                () -> V2Constants.HOOD_POS_AT_25, v -> V2Constants.HOOD_POS_AT_25 = v);
        number("ShotTable.RPM_SCALE", () -> TurretHoodFlower.shotTableSpeedScale, v -> TurretHoodFlower.shotTableSpeedScale = v,
                () -> ShotTable.RPM_SCALE, v -> ShotTable.RPM_SCALE = v);
        number("FLOWER_BAR_DOWN", () -> TurretHoodFlower.flowerBarDown, v -> TurretHoodFlower.flowerBarDown = v,
                () -> V2Constants.FLOWER_BAR_DOWN, v -> V2Constants.FLOWER_BAR_DOWN = v);
        number("FLOWER_BAR_STOWED", () -> TurretHoodFlower.flowerBarStowed, v -> TurretHoodFlower.flowerBarStowed = v,
                () -> V2Constants.FLOWER_BAR_STOWED, v -> V2Constants.FLOWER_BAR_STOWED = v);
        number("TURRET_MAX_SPEED_DEG_PER_S", () -> TurretHoodFlower.turretMaxSpeed, v -> TurretHoodFlower.turretMaxSpeed = v,
                () -> V2Constants.TURRET_MAX_SPEED_DEG_PER_S, v -> V2Constants.TURRET_MAX_SPEED_DEG_PER_S = v);
        number("TURRET_MAX_ACCEL_DEG_PER_S2", () -> TurretHoodFlower.turretMaxAccel, v -> TurretHoodFlower.turretMaxAccel = v,
                () -> V2Constants.TURRET_MAX_ACCEL_DEG_PER_S2, v -> V2Constants.TURRET_MAX_ACCEL_DEG_PER_S2 = v);
    }

    /** Typed into Panels: to the robot. Changed by the code: to the page. Both at once: Panels wins. */
    public static synchronized void sync() {
        TWIN.read();
        for (Link l : LINKS) {
            double page = l.page.getAsDouble();
            if (page != l.last) {
                l.setRobot.accept(page);
                l.last = page;
            } else {
                double robot = l.robot.getAsDouble();
                if (robot != l.last) {
                    l.setPage.accept(robot);
                    l.last = robot;
                }
            }
        }
        TWIN.write();
    }

    /** What differs from the code this app was built from, one line each: what to save, as all of it is
     *  lost when the robot restarts. */
    public static synchronized List<String> changes() {
        List<String> out = new ArrayList<>();
        for (Link l : LINKS) {
            double now = l.robot.getAsDouble();
            if (now != l.atStart) out.add(l.codeName + ": " + text(l.atStart) + " -> " + text(now));
        }
        return out;
    }

    private static String text(double v) {
        String t = String.format(Locale.ROOT, "%.6f", v);
        return t.replaceAll("0+$", "").replaceAll("\\.$", "");
    }
}
