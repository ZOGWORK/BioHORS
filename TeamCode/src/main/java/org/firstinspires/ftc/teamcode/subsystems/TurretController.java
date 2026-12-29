package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aim.AimController;

import java.util.function.Supplier;

/**
 * The V2 turret: one servo (an Axon MAX MK2) geared onto a pinion, which turns the turret ring
 * (gearing in {@link V2Constants}).
 *
 * Angles are turret degrees, CCW positive seen from above, 0 = shooter pointing straight forward,
 * the same sense as field headings. If a positive command turns the turret clockwise on the robot,
 * flip TURRET_DIRECTION in V2Constants.
 *
 * Motion profile (the team, 2026-12-29, V2Constants.SERVO_PROFILES_ENABLED): a big change of aim (PLAY, an
 * X reset, the other cell) speeds up, cruises and slows down instead of being sent whole. Following a
 * target as the robot moves is not slowed: a command changing no faster than TURRET_MAX_SPEED_DEG_PER_S
 * is passed straight on, so the profile adds no lag to the tracking. {@link #commandDeg()} is where it is
 * asked to be, {@link #setpointDeg()} what the servo is being sent now.
 *
 * A servo reports no position, so {@link #estimatedAngleDeg()} is a model: the setpoint, followed at
 * TURRET_SPEED_DEG_PER_S. Use it only to decide when to fire.
 */
public class TurretController {

    private final Servo servo;
    private final ElapsedTime sinceUpdate, sinceCommand, sinceStep;
    /** How far the setpoint still is from the command, degrees: profiled to 0. */
    private final MotionProfile behind = new MotionProfile();

    private double commandDeg = 0.0;
    private double estimatedDeg = 0.0;
    private boolean lastCommandReachable = true;

    public TurretController(Servo servo) {
        this(servo, ElapsedTime::new);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public TurretController(Servo servo, Supplier<ElapsedTime> timers) {
        this.servo = servo;
        this.sinceUpdate = timers.get();
        this.sinceCommand = timers.get();
        this.sinceStep = timers.get();
        servo.setDirection(V2Constants.TURRET_DIRECTION);
        // Set, not left to the SDK's default: SERVO_RANGE_DEG is for exactly this range, and past it the
        // Axon can spin without stopping.
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(
                    new PwmControl.PwmRange(V2Constants.SERVO_PWM_LOW_US, V2Constants.SERVO_PWM_HIGH_US));
        }
        setAngleDeg(0.0);
    }

    /** The right limit, degrees: TURRET_MIN_DEG, or where the servo's measured travel ends if sooner. */
    public static double minDeg() {
        return Math.max(V2Constants.TURRET_MIN_DEG, -V2Constants.TURRET_CENTRE_POS
                * V2Constants.SERVO_RANGE_DEG * V2Constants.TURRET_DEG_PER_SERVO_DEG);
    }

    /** The left limit, degrees: TURRET_MAX_DEG, or where the servo's measured travel ends if sooner. */
    public static double maxDeg() {
        return Math.min(V2Constants.TURRET_MAX_DEG, (1.0 - V2Constants.TURRET_CENTRE_POS)
                * V2Constants.SERVO_RANGE_DEG * V2Constants.TURRET_DEG_PER_SERVO_DEG);
    }

    /** Servo position for a turret angle (may fall outside [0, 1]). */
    public static double servoPositionFor(double turretDeg) {
        double servoDeg = turretDeg / V2Constants.TURRET_DEG_PER_SERVO_DEG;
        return V2Constants.TURRET_CENTRE_POS + servoDeg / V2Constants.SERVO_RANGE_DEG;
    }

    /**
     * Point the turret at {@code turretDeg}, clamped to the soft limits. Returns false when the
     * angle was outside them (the turret stops at the limit; the driver must turn the chassis).
     * Already turned past a side, it stays on that side: a target straight behind flips between +180
     * and -180, and following that would swing the turret almost a full turn each time.
     */
    public boolean setAngleDeg(double turretDeg) {
        double clamped = Math.max(minDeg(), Math.min(maxDeg(), turretDeg));
        lastCommandReachable = clamped == turretDeg;
        if (!lastCommandReachable && Math.abs(commandDeg) > 90.0) {
            clamped = commandDeg > 0 ? maxDeg() : minDeg();
        }
        double change = clamped - commandDeg;
        double canFollow = V2Constants.TURRET_MAX_SPEED_DEG_PER_S * Math.min(sinceCommand.seconds(), MotionProfile.MAX_STEP_S);
        sinceCommand.reset();
        commandDeg = clamped;
        // A jump: the setpoint stays where it is and is profiled over. Less than one: it moves along.
        if (Math.abs(change) > canFollow) behind.shift(-change);
        stepSetpoint();
        return lastCommandReachable;
    }

    /** The servo's next position: the command, plus what is left of the last jump. */
    private void stepSetpoint() {
        double dt = sinceStep.seconds();
        sinceStep.reset();
        if (V2Constants.SERVO_PROFILES_ENABLED) {
            behind.step(0.0, dt, V2Constants.TURRET_MAX_SPEED_DEG_PER_S, V2Constants.TURRET_MAX_ACCEL_DEG_PER_S2);
        } else {
            behind.jumpTo(0.0);
        }
        servo.setPosition(clip01(servoPositionFor(setpointDeg())));
    }

    /** What the servo is being sent, degrees, inside the limits. */
    public double setpointDeg() {
        return Math.max(minDeg(), Math.min(maxDeg(), commandDeg + behind.position()));
    }

    /** Send it the whole way now (the OpMode is ending, no more loops will come). */
    public void finishMove() {
        behind.jumpTo(0.0);
        stepSetpoint();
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

    /** Once per loop: the profile's next step, then the position estimate after it. */
    public void update() {
        stepSetpoint();
        double dt = sinceUpdate.seconds();
        sinceUpdate.reset();
        double step = V2Constants.TURRET_SPEED_DEG_PER_S * dt;
        double error = setpointDeg() - estimatedDeg;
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
