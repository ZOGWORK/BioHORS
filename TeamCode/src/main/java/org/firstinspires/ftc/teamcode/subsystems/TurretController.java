package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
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
 * Kept gentle on the servo (the team, 2026-12-30: an Axon broke; V2Constants.SERVO_PROFILES_ENABLED):
 *   - everything it is sent goes through one speed and acceleration limit (TURRET_MAX_*), following the
 *     hive included. So it trails a turning robot (about 8 deg at 90 deg/s) and catches up as that stops,
 *     and it never swings past the aim. {@link #isOnTarget()} is false while it trails;
 *   - once there it rests: the servo is sent nothing new until the aim is TURRET_QUIET_DEG away. Before,
 *     the noise in a still robot's position moved it, back and forth, every loop;
 *   - it is written once a loop, in {@link #update()}, which every loop must call;
 *   - an OpMode's end leaves it where it is, and the next one starts from there, so neither throws it.
 * {@link #commandDeg()} is where it is asked to be, {@link #setpointDeg()} what the servo was last sent.
 *
 * Let go when it is jammed or turns by itself, if its position wire is in and calibrated ({@link TurretGuard}):
 * {@link #jammed()} stays true, and nothing is sent, until {@link #retry()} or the next OpMode.
 *
 * Without that wire a servo reports no position, so {@link #estimatedAngleDeg()} is a model: the setpoint, followed at
 * TURRET_SPEED_DEG_PER_S. Use it only to decide when to fire.
 */
public class TurretController {

    private final Servo servo;
    private static final String KEY_LAST_SENT = "biohors.turretDeg";

    private final ElapsedTime sinceUpdate;
    /** What the servo is sent, turret degrees. */
    private final MotionProfile sent = new MotionProfile();
    private boolean resting = false;
    private final TurretGuard guard;
    private boolean jammed = false;

    private double commandDeg = 0.0;
    private double estimatedDeg = 0.0;
    private boolean lastCommandReachable = true;

    public TurretController(Servo servo) {
        this(servo, new TurretGuard(null));
    }

    /** With the Axon's position wire (TurretGuard.fromConfig). */
    public TurretController(Servo servo, TurretGuard guard) {
        this(servo, guard, ElapsedTime::new);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public TurretController(Servo servo, TurretGuard guard, Supplier<ElapsedTime> timers) {
        this.servo = servo;
        this.guard = guard;
        this.sinceUpdate = timers.get();
        servo.setDirection(V2Constants.TURRET_DIRECTION);
        // Set, not left to the SDK's default: SERVO_RANGE_DEG is for exactly this range, and past it the
        // Axon can spin without stopping.
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(
                    new PwmControl.PwmRange(V2Constants.SERVO_PWM_LOW_US, V2Constants.SERVO_PWM_HIGH_US));
        }
        // From where it really is, if its wire says; else where the last OpMode left it, if one did: forward comes in update(), along the profile.
        Object last = OpMode.blackboard.get(KEY_LAST_SENT);
        double measured = guard.measuredDeg();
        sent.jumpTo(!Double.isNaN(measured) ? measured : last instanceof Double ? (Double) last : 0.0);
        sent.jumpTo(setpointDeg());   // inside the limits
        estimatedDeg = sent.position();
        write();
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
     * Point the turret at {@code turretDeg}, from the next {@link #update()} on, clamped to the soft limits. Returns false when the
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
        commandDeg = clamped;
        return lastCommandReachable;
    }

    /** The servo's next position, or nothing at all while it rests near enough to the command. */
    private void step(double dt) {
        if (!V2Constants.SERVO_PROFILES_ENABLED) {
            sent.jumpTo(commandDeg);
            write();
            return;
        }
        if (!(dt > 0.0)) return;
        if (resting && Math.abs(commandDeg - sent.position()) <= V2Constants.TURRET_QUIET_DEG) return;
        sent.step(commandDeg, dt, V2Constants.TURRET_MAX_SPEED_DEG_PER_S, V2Constants.TURRET_MAX_ACCEL_DEG_PER_S2);
        resting = sent.position() == commandDeg && sent.velocity() == 0.0;   // step() lands exactly
        write();
    }

    private void write() {
        servo.setPosition(clip01(servoPositionFor(setpointDeg())));
        OpMode.blackboard.put(KEY_LAST_SENT, setpointDeg());
    }

    /** What the servo was last sent, degrees, inside the limits. */
    public double setpointDeg() {
        return Math.max(minDeg(), Math.min(maxDeg(), sent.position()));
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

    /** Once per loop: the servo's next step, then the position estimate after it. */
    public void update() {
        double dt = sinceUpdate.seconds();
        sinceUpdate.reset();
        double measured = guard.measuredDeg();
        if (!jammed && guard.update(estimatedDeg, measured, dt)) {
            jammed = true;
            if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();   // the next setPosition turns it on
        }
        if (jammed) {   // send nothing; know where it is
            if (!Double.isNaN(measured)) sent.jumpTo(measured);
            estimatedDeg = setpointDeg();
            return;
        }
        step(dt);
        double step = V2Constants.TURRET_SPEED_DEG_PER_S * dt;
        double error = setpointDeg() - estimatedDeg;
        estimatedDeg += Math.max(-step, Math.min(step, error));
    }

    /** Let go: it was jammed, or turning by itself. Nothing is sent to the servo until retry(). */
    public boolean jammed() {
        return jammed;
    }

    /** The driver asks for another try: from where it is now, along the profile. Nothing if not jammed. */
    public void retry() {
        if (!jammed) return;
        jammed = false;
        resting = false;
        guard.reset();
    }

    /** Where the turret really is, degrees; NaN with no calibrated position wire. */
    public double measuredDeg() {
        return guard.measuredDeg();
    }

    public double commandDeg() {
        return commandDeg;
    }

    public double estimatedAngleDeg() {
        return estimatedDeg;
    }

    /** The last command was inside the limits and the turret has (by estimate) got there. */
    public boolean isOnTarget() {
        if (jammed && Double.isNaN(guard.measuredDeg())) return false;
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
