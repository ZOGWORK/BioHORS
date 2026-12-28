package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The adjustable-hood shooter's second motor, on the same wheel as the first (1:1 both, the team,
 * 2026-12-24). It copies the first motor's power (times V2Constants.SHOOTER_2_POWER); only the first motor's encoder closes the speed loop.
 *
 * Two motors on one wheel must push the same way. If V2Constants.SHOOTER_2_DIRECTION is wrong they
 * fight: near-stall current in both. So while driven, this motor is switched off, for the rest of the
 * OpMode, after FIGHT_S of either:
 *   - the two encoders turning opposite ways (they share a wheel, so one direction is wrong), or
 *   - the first motor not turning at all (they are holding each other).
 * The first motor then runs alone. FIGHT_S is shorter than SHOOTER_ENCODER_DEAD_S, so the wheel is
 * free again before the first motor's own encoder check trips.
 */
public class SecondShooterMotor {

    /** How long the motors may fight before this one is cut, seconds. SET BY HAND: under
     *  MechanismConstants.SHOOTER_ENCODER_DEAD_S (0.5), over a normal start's first loops. */
    public static final double FIGHT_S = 0.25;

    /** The most one loop counts toward FIGHT_S, seconds: the first loop after INIT, or one long stall of
     *  the loop, is not a fight. SET BY HAND: so it always takes at least 5 loops. */
    static final double MAX_LOOP_S = 0.05;

    private final DcMotorEx first, second;
    private double lastWritten = Double.NaN;
    private double fightingS = 0.0;
    private boolean fault = false;

    public SecondShooterMotor(DcMotorEx first, DcMotorEx second) {
        this.first = first;
        this.second = second;
        second.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        second.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    /** The second motor, direction set, or null with V2Constants.SHOOTER_TWO_MOTORS off. On, a config
     *  without it is an error at INIT: one motor would be dragging the other. */
    public static SecondShooterMotor fromConfig(HardwareMap hardwareMap, DcMotorEx first) {
        if (!V2Constants.SHOOTER_TWO_MOTORS) return null;
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, V2Constants.SHOOTER_2_NAME);
        motor.setDirection(V2Constants.SHOOTER_2_DIRECTION);
        return new SecondShooterMotor(first, motor);
    }

    /** Once a loop, after the first motor's power is written: copies it, unless the two are fighting. */
    public void update(double firstPower, double dt) {
        double deadTicksPerS = MechanismConstants.SHOOTER_ENCODER_DEAD_RPM * MechanismConstants.V2_SHOOTER.ticksPerRev / 60.0;
        double v1 = first.getVelocity(), v2 = second.getVelocity();
        boolean driven = firstPower >= MechanismConstants.SHOOTER_ENCODER_CHECK_POWER;
        boolean opposite = Math.abs(v1) > deadTicksPerS && Math.abs(v2) > deadTicksPerS && v1 * v2 < 0;
        fightingS = driven && (opposite || Math.abs(v1) < deadTicksPerS) ? fightingS + Math.min(dt, MAX_LOOP_S) : 0.0;
        if (fightingS >= FIGHT_S) fault = true;
        write(fault ? 0.0 : firstPower * Math.max(0.0, Math.min(1.0, V2Constants.SHOOTER_2_POWER)));
    }

    public void stop() {
        write(0.0);
    }

    /** True once this motor was cut for fighting the first (until the OpMode ends). */
    public boolean fault() {
        return fault;
    }

    private void write(double power) {
        if (power == lastWritten) return;
        second.setPower(power);
        lastWritten = power;
    }
}
