package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * One shooter: a single encoder motor under a custom PIDF velocity loop, with an optional bang-bang
 * spin-up and recovery ({@link Config#bangBangRpm}).
 *
 * The robot has TWO of these, fully independent -- one for pollen, one for
 * nectar -- each with its own target RPM and gains. The gains live in a
 * {@link Config} (see MechanismConstants.POLLEN_SHOOTER / NECTAR_SHOOTER),
 * and this controller reads them every loop, so live edits take effect
 * without a restart.
 *
 * Spin direction is set on the motor in the OpMode, not here.
 *
 * Encoder check: if the motor is driven at SHOOTER_ENCODER_CHECK_POWER or more for
 * SHOOTER_ENCODER_DEAD_S and the encoder reads under SHOOTER_ENCODER_DEAD_RPM, the encoder (or the
 * motor) is dead. The loop would otherwise wind up to full power forever; from then on the shooter
 * runs on its feedforward alone (the power the target needs, no PID) and {@link #encoderFault()} is
 * true. A backwards encoder (wired or set reversed: it reads NEGATIVE rpm while pushed forward, so
 * the loop pushes harder and harder) is caught the same way and also sets
 * {@link #encoderReversed()}. Both stay latched until the OpMode ends. A wheel that never reads speed is never at target,
 * so the fire interlock keeps the gates shut: a dead motor and a dead encoder look the same.
 */
public class ShooterController {

    /**
     * Per-shooter tuning values. Every value has a provenance label where
     * it is assigned in MechanismConstants; nothing here is measured yet.
     */
    public static class Config {
        public String label;

        /** Encoder ticks per FLYWHEEL revolution (motor ticks x gear ratio). */
        public double ticksPerRev;

        public double kP;
        public double kI;
        public double kD;
        public double kF;
        /**
         * Static-friction power: the power it takes just to keep the flywheel turning, added while
         * the target is above zero. Voltage-compensated like the feedforward. 0 = off.
         */
        public double kS;
        public double integralLimit;
        public double derivativeAlpha;
        public double rpmFilterAlpha;
        public double powerSmoothingAlpha;

        public double targetRpm;
        public double rpmTolerance;

        /**
         * Feedforward reference: motor-encoder ticks/sec at full power at the
         * reference voltage. The encoder is on the motor, so this does not
         * change with an external gear ratio (only ticksPerRev does).
         */
        public double ffReferenceVoltage;
        public double ffReferenceMaxTicksPerSec;

        /**
         * False (the default): the output is clamped to [0, 1], so above the target the flywheel just
         * coasts (the motor is on FLOAT) and is never driven backwards. Reverse power on a spinning
         * flywheel is plugging: a very high current, heat, and no use. True: [-1, 1] as before.
         */
        public boolean allowReverse;

        /**
         * Bang-bang: more than this many rpm below the target the power is full, more than this many
         * above it is 0, both at once (no powerSmoothingAlpha, the integral frozen). Inside, the PIDF
         * holds the speed. Only for targets of bangBangMinTargetRpm or more: at a slow idle full
         * power passes the target before the encoder shows it. 0 = off, the PIDF alone.
         */
        public double bangBangRpm;
        public double bangBangMinTargetRpm;

        /**
         * Gain schedule by TARGET rpm, ascending. Null or empty: kP, kI and kD above for every
         * target. Otherwise the feedback gains come from these tables, linear between points and
         * held beyond the ends; kF and kS stay single values. A NaN entry means the plain kP / kI /
         * kD (so a Panels edit of those still reaches that point). Why: the hub's velocity moves in steps
         * of about 43 rpm (a 28-tick encoder), so kP x 43 rpm is a big power jump at a slow target
         * whose feedforward is small: gains that hold full speed make the idle jitter.
         */
        public double[] gainScheduleRpm;
        public double[] gainScheduleKp;
        public double[] gainScheduleKi;
        public double[] gainScheduleKd;
    }

    private final Config config;
    private final DcMotorEx motor;
    private final Telemetry telemetry; // nullable
    private final VoltageSensor voltageSensor; // nullable
    /** A power change smaller than this is not written to the motor (a hub command each). A move
     *  to exactly zero is always written. SET BY HAND: 0.002 of full power, about 12 rpm of
     *  feedforward on a 6000 rpm motor, inside every shooter's rpm tolerance. */
    public static double POWER_WRITE_EPSILON = 0.002;
    private double lastWrittenPower = Double.NaN;
    private SecondShooterMotor secondMotor; // nullable: another motor on the same wheel
    private DoubleSupplier voltageSource; // nullable: when set, used instead of reading the sensor
    private final ElapsedTime timer = new ElapsedTime();

    // --- Internal state ---
    private double targetRpm;
    private double lastMeasuredRpm = 0.0;
    private double integralSum = 0.0;
    private double lastDerivativeEstimate = 0.0;
    private int lastPos = 0;
    private double currentRpm = 0.0;
    private double lastAppliedPower = 0.0;

    private boolean shooterOn = false;
    private double encoderSilentS = 0.0;
    private double encoderBackwardS = 0.0;
    private boolean encoderFault = false;
    private boolean bangBang = false;
    private boolean encoderReversed = false;
    private boolean lastAtTarget = false;
    private boolean justReachedTargetFlag = false;

    public ShooterController(Config config, DcMotor motor,
                             Telemetry telemetry, VoltageSensor voltageSensor) {
        if (!(motor instanceof DcMotorEx)) {
            throw new IllegalArgumentException(config.label + " shooter must be a DcMotorEx");
        }
        this.config = config;
        this.motor = (DcMotorEx) motor;
        this.telemetry = telemetry;
        this.voltageSensor = voltageSensor;
        this.targetRpm = config.targetRpm;

        try {
            // Our own PIDF does the velocity control, so the motor runs open
            // loop; getVelocity() still reads the encoder.
            this.motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            this.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            this.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        } catch (Exception e) {
            if (telemetry != null) telemetry.addData(config.label + ".init", "config failed: " + e.getMessage());
        }

        timer.reset();
        lastPos = this.motor.getCurrentPosition();
    }

    /** Take the battery voltage from {@code source} (a shared, cached reading) instead of reading
     *  the sensor every update. */
    public void setVoltageSource(DoubleSupplier source) {
        voltageSource = source;
    }

    /** Another motor on the same wheel, given this motor's power every update. */
    public void setSecondMotor(SecondShooterMotor second) {
        secondMotor = second;
    }

    /** True when the second motor was cut for fighting this one. */
    public boolean secondMotorFault() {
        return secondMotor != null && secondMotor.fault();
    }

    public String getLabel() {
        return config.label;
    }

    public void setTargetRpm(double rpm) {
        if (rpm != targetRpm) {
            // Reset on setpoint changes so the integral does not carry over.
            integralSum = 0.0;
            lastDerivativeEstimate = 0.0;
        }
        targetRpm = rpm;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public void adjustTargetRpm(double delta) {
        setTargetRpm(Math.max(0.0, targetRpm + delta));
    }

    /** True when switched on and spinning at {@code fraction} of the target or more. */
    public boolean atLeastFractionOfTarget(double fraction) {
        return shooterOn && targetRpm > 0 && currentRpm >= fraction * targetRpm;
    }

    public boolean isAtTarget() {
        return Math.abs(targetRpm - currentRpm) <= config.rpmTolerance;
    }

    public void toggleShooterOn() {
        shooterOn = !shooterOn;
    }

    public void setShooterOn(boolean on) {
        shooterOn = on;
    }

    public boolean isShooterOn() {
        return shooterOn;
    }

    public double getCurrentRpm() {
        return currentRpm;
    }

    /** True while the last update was bang-bang (full power or none), not the PIDF. */
    public boolean isBangBang() {
        return bangBang;
    }

    public double getLastAppliedPower() {
        return lastAppliedPower;
    }

    /** The encoder's speed right now, rpm, read without running the loop (the pre-match check). */
    public double measuredRpmNow() {
        try {
            return (motor.getVelocity() * 60.0) / config.ticksPerRev;
        } catch (Exception e) {
            return Double.NaN;
        }
    }

    /** True once the encoder check has found the wheel driven but silent or backwards (latched). */
    public boolean encoderFault() {
        return encoderFault;
    }

    /** True when the fault was a backwards reading (wired or set reversed), not a silent one. */
    public boolean encoderReversed() {
        return encoderReversed;
    }

    public boolean justReachedTarget() {
        if (justReachedTargetFlag) {
            justReachedTargetFlag = false;
            return true;
        }
        return false;
    }

    /** Call once per loop. Computes PIDF output and writes it to the motor. */
    public void update() {
        double dt = timer.seconds();
        if (dt <= 0) dt = 1e-3;

        double currentRpmNow = readRpm(dt);
        // Low-pass filter on measured RPM (alpha = 1 => no filtering).
        currentRpm = config.rpmFilterAlpha * currentRpmNow + (1.0 - config.rpmFilterAlpha) * currentRpm;

        timer.reset();

        double error = targetRpm - currentRpm;

        // Integral with clamping (anti-windup).
        double integralBefore = integralSum;
        integralSum += error * dt;
        if (integralSum > config.integralLimit) integralSum = config.integralLimit;
        if (integralSum < -config.integralLimit) integralSum = -config.integralLimit;

        // Derivative on the measured speed, not the error, low-passed: equal to d(error)/dt while
        // the target holds, and no kick when it changes.
        double rawDeriv = -(currentRpm - lastMeasuredRpm) / dt;
        lastMeasuredRpm = currentRpm;
        double deriv = config.derivativeAlpha * lastDerivativeEstimate + (1.0 - config.derivativeAlpha) * rawDeriv;
        lastDerivativeEstimate = deriv;

        // Feedforward: fraction of max speed at current battery voltage.
        double voltage = getBatteryVoltage();
        double maxTicksPerSec = (voltage / config.ffReferenceVoltage) * config.ffReferenceMaxTicksPerSec;
        if (maxTicksPerSec < 1e-3) maxTicksPerSec = 1e-3;
        double targetTicksPerSec = (targetRpm * config.ticksPerRev) / 60.0;
        double ff = (targetTicksPerSec / maxTicksPerSec) * config.kF;
        if (targetRpm > 0) ff += config.kS * (config.ffReferenceVoltage / Math.max(voltage, 1e-3));

        // Encoder check: driven hard forward, but the encoder says the wheel is not turning, or is
        // turning backwards.
        boolean pushedForward = shooterOn && lastAppliedPower >= MechanismConstants.SHOOTER_ENCODER_CHECK_POWER;
        if (!encoderFault && pushedForward && Math.abs(currentRpmNow) < MechanismConstants.SHOOTER_ENCODER_DEAD_RPM) {
            encoderSilentS += dt;
            if (encoderSilentS >= MechanismConstants.SHOOTER_ENCODER_DEAD_S) encoderFault = true;
        } else {
            encoderSilentS = 0.0;
        }
        if (!encoderFault && pushedForward && currentRpmNow <= -MechanismConstants.SHOOTER_ENCODER_DEAD_RPM) {
            encoderBackwardS += dt;
            if (encoderBackwardS >= MechanismConstants.SHOOTER_ENCODER_DEAD_S) {
                encoderFault = true;
                encoderReversed = true;
            }
        } else {
            encoderBackwardS = 0.0;
        }

        // PIDF output, clamped. With a dead encoder: the feedforward alone, no feedback to wind up.
        double out = encoderFault ? ff
                : ff + (gainAt(config.gainScheduleKp, config.kP) * error)
                + (gainAt(config.gainScheduleKi, config.kI) * integralSum)
                + (gainAt(config.gainScheduleKd, config.kD) * deriv);
        double minOut = config.allowReverse ? -1.0 : 0.0;
        // Held at the bottom clamp and still above target: the integral stops (no running away
        // negative while the output cannot follow it).
        if (out < minOut && error < 0) integralSum = integralBefore;
        out = Math.max(minOut, Math.min(1.0, out));

        // Bang-bang far from the target. Not on a dead encoder, whose speed means nothing.
        boolean wasBangBang = bangBang;
        bangBang = shooterOn && !encoderFault && config.bangBangRpm > 0
                && targetRpm > 0 && targetRpm >= config.bangBangMinTargetRpm && Math.abs(error) > config.bangBangRpm;
        if (bangBang) {
            out = error > 0 ? 1.0 : 0.0;
            integralSum = integralBefore;
        }

        if (!shooterOn) out = 0.0;

        // Power smoothing (alpha = 1 => no smoothing).
        double smoothedOut = config.powerSmoothingAlpha * out + (1.0 - config.powerSmoothingAlpha) * lastAppliedPower;
        // Into and out of bang-bang at once: a smoothed tail of full power would overshoot.
        if (shooterOn && (bangBang || wasBangBang)) smoothedOut = out;
        // Switched off: the smoothed tail ends at a real zero, not a residue under POWER_WRITE_EPSILON.
        if (out == 0.0 && Math.abs(smoothedOut) < POWER_WRITE_EPSILON) smoothedOut = 0.0;

        try {
            boolean changed = Double.isNaN(lastWrittenPower) || (smoothedOut == 0.0
                    ? lastWrittenPower != 0.0 : Math.abs(smoothedOut - lastWrittenPower) >= POWER_WRITE_EPSILON);
            if (changed) {
                motor.setPower(smoothedOut);
                lastWrittenPower = smoothedOut;
            }
            if (secondMotor != null) secondMotor.update(lastWrittenPower, dt);
        } catch (Exception e) {
            if (telemetry != null) telemetry.addData(config.label + ".power", "setPower failed: " + e.getMessage());
        }

        lastAppliedPower = smoothedOut;

        // At-target detection (rising edge sets justReachedTargetFlag).
        boolean atTargetNow = Math.abs(error) <= config.rpmTolerance;
        if (atTargetNow && !lastAtTarget) {
            justReachedTargetFlag = true;
        }
        lastAtTarget = atTargetNow;
    }

    private double getBatteryVoltage() {
        try {
            if (voltageSource != null) {
                double v = voltageSource.getAsDouble();
                if (v > 1e-3) return v;
            } else if (voltageSensor != null) {
                double v = voltageSensor.getVoltage();
                if (v > 1e-3) return v;
            }
        } catch (Exception ignored) {
        }
        return 11.0; // fallback
    }

    /** A feedback gain at the current target: the schedule's, linear between its points, or
     *  {@code fixed} with no schedule. */
    private double gainAt(double[] table, double fixed) {
        return scheduledGain(config.gainScheduleRpm, table, fixed, targetRpm);
    }

    /** The gain {@code table} at {@code rpm} over {@code rpms} (ascending), linear between points
     *  and held beyond the ends; {@code fixed} when there is no usable schedule. */
    public static double scheduledGain(double[] rpms, double[] table, double fixed, double rpm) {
        if (rpms == null || table == null || rpms.length == 0 || table.length != rpms.length) return fixed;
        if (rpm <= rpms[0]) return entry(table, 0, fixed);
        for (int i = 1; i < rpms.length; i++) {
            if (rpm <= rpms[i]) {
                double f = (rpm - rpms[i - 1]) / Math.max(1e-9, rpms[i] - rpms[i - 1]);
                double a = entry(table, i - 1, fixed);
                return a + f * (entry(table, i, fixed) - a);
            }
        }
        return entry(table, table.length - 1, fixed);
    }

    private static double entry(double[] table, int i, double fixed) {
        return Double.isNaN(table[i]) ? fixed : table[i];
    }

    private double readRpm(double dtSeconds) {
        // Prefer built-in velocity; fall back to position diff.
        double ticksPerSecond;
        try {
            ticksPerSecond = motor.getVelocity(); // ticks/sec
            lastPos = motor.getCurrentPosition();
        } catch (Exception e) {
            int pos = motor.getCurrentPosition();
            int delta = pos - lastPos;
            lastPos = pos;
            double dt = (dtSeconds <= 0) ? 1e-3 : dtSeconds;
            ticksPerSecond = delta / dt;
        }
        return (ticksPerSecond * 60.0) / config.ticksPerRev;
    }
}
