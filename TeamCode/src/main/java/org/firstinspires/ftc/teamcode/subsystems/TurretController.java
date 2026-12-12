package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aim.AimController;

import java.util.function.Supplier;

/**
 * The V2 turret: two servos geared together onto one pinion, which turns the turret ring
 * (gearing in {@link V2Constants}). Both servos always get the same command (plus a small trim on
 * the right one), so they share the load instead of fighting.
 *
 * Angles are turret degrees, CCW positive seen from above, 0 = shooter pointing straight forward,
 * the same sense as field headings. If a positive command turns the turret clockwise on the robot,
 * reverse BOTH servos in V2Constants.
 *
 * A servo reports no position, so {@link #estimatedAngleDeg()} is a model: the command, reached at
 * TURRET_SPEED_DEG_PER_S. Use it only to decide when to fire.
 */
public class TurretController {

    private final Servo left;
    private final Servo right;
    private final ElapsedTime sinceUpdate;

    private double commandDeg = 0.0;
    private double estimatedDeg = 0.0;
    private boolean lastCommandReachable = true;

    public TurretController(Servo left, Servo right) {
        this(left, right, ElapsedTime::new);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public TurretController(Servo left, Servo right, Supplier<ElapsedTime> timers) {
        this.left = left;
        this.right = right;
        this.sinceUpdate = timers.get();
        left.setDirection(V2Constants.TURRET_LEFT_DIRECTION);
        right.setDirection(V2Constants.TURRET_RIGHT_DIRECTION);
        // The SDK's default 600-2400 us pulse gives only ~270 deg; the goBILDA servo does 300 deg
        // on 500-2500 us, which is what SERVO_RANGE_DEG assumes.
        PwmControl.PwmRange range =
                new PwmControl.PwmRange(V2Constants.SERVO_PWM_LOW_US, V2Constants.SERVO_PWM_HIGH_US);
        if (left instanceof PwmControl) ((PwmControl) left).setPwmRange(range);
        if (right instanceof PwmControl) ((PwmControl) right).setPwmRange(range);
        setAngleDeg(0.0);
    }

    /** Servo position for a turret angle (before trim; may fall outside [0, 1]). */
    public static double servoPositionFor(double turretDeg) {
        double servoDeg = turretDeg / V2Constants.TURRET_DEG_PER_SERVO_DEG;
        return V2Constants.TURRET_CENTRE_POS + servoDeg / V2Constants.SERVO_RANGE_DEG;
    }

    /**
     * Point the turret at {@code turretDeg}, clamped to the soft limits. Returns false when the
     * angle was outside them (the turret stops at the limit; the driver must turn the chassis).
     */
    public boolean setAngleDeg(double turretDeg) {
        double clamped = Math.max(V2Constants.TURRET_MIN_DEG, Math.min(V2Constants.TURRET_MAX_DEG, turretDeg));
        lastCommandReachable = clamped == turretDeg;
        commandDeg = clamped;
        double pos = servoPositionFor(clamped);
        left.setPosition(clip01(pos));
        right.setPosition(clip01(pos + V2Constants.TURRET_RIGHT_TRIM_POS));
        return lastCommandReachable;
    }

    /**
     * Floor distance, inches, from the turret pivot (TURRET_X/Y_OFFSET_IN off the drive centre, robot
     * frame, rotated by the heading) to a field point. The shot's distance for a distance-to-rpm table.
     */
    public static double distanceToTargetIn(double robotX, double robotY, double robotHeading,
                                            double targetX, double targetY) {
        double cos = Math.cos(robotHeading);
        double sin = Math.sin(robotHeading);
        double pivotX = robotX + cos * V2Constants.TURRET_X_OFFSET_IN - sin * V2Constants.TURRET_Y_OFFSET_IN;
        double pivotY = robotY + sin * V2Constants.TURRET_X_OFFSET_IN + cos * V2Constants.TURRET_Y_OFFSET_IN;
        return Math.hypot(targetX - pivotX, targetY - pivotY);
    }

    /**
     * Turret angle, degrees, that points the shooter at a field point, wrapped to (-180, 180].
     * Pose in the field frame (inches, heading radians CCW); the turret pivot may sit off the drive
     * centre (TURRET_X/Y_OFFSET_IN, robot frame).
     */
    public static double angleToTargetDeg(double robotX, double robotY, double robotHeading,
                                          double targetX, double targetY) {
        double cos = Math.cos(robotHeading);
        double sin = Math.sin(robotHeading);
        double pivotX = robotX + cos * V2Constants.TURRET_X_OFFSET_IN - sin * V2Constants.TURRET_Y_OFFSET_IN;
        double pivotY = robotY + sin * V2Constants.TURRET_X_OFFSET_IN + cos * V2Constants.TURRET_Y_OFFSET_IN;
        double bearing = AimController.bearingTo(pivotX, pivotY, targetX, targetY);
        return Math.toDegrees(AimController.wrap(bearing - robotHeading));
    }

    /** Aim at a field point. Returns false when it lies outside the turret's limits. */
    public boolean aimAt(double robotX, double robotY, double robotHeading, double targetX, double targetY) {
        return setAngleDeg(angleToTargetDeg(robotX, robotY, robotHeading, targetX, targetY));
    }

    /** Once per loop: moves the position estimate toward the command. */
    public void update() {
        double dt = sinceUpdate.seconds();
        sinceUpdate.reset();
        double step = V2Constants.TURRET_SPEED_DEG_PER_S * dt;
        double error = commandDeg - estimatedDeg;
        estimatedDeg += Math.max(-step, Math.min(step, error));
    }

    public double commandDeg() {
        return commandDeg;
    }

    public double estimatedAngleDeg() {
        return estimatedDeg;
    }

    /** The last command was inside the limits and the turret has (by estimate) got there. */
    public boolean isOnTarget() {
        return lastCommandReachable
                && Math.abs(commandDeg - estimatedDeg) <= V2Constants.TURRET_ON_TARGET_DEG;
    }

    /** The last command was inside the soft limits. */
    public boolean lastCommandReachable() {
        return lastCommandReachable;
    }

    private static double clip01(double p) {
        return Math.max(0.0, Math.min(1.0, p));
    }
}
