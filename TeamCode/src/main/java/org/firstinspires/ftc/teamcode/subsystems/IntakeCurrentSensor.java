package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.function.Supplier;

/**
 * V2: tells when the robot is FULL (four pollen) from the intake motor's current. Four pollen
 * stack back to the intake rollers and press on them, so the motor works harder and draws more
 * current. One to three sit further up in the transfer and barely change it, so this reads full /
 * not full, not a count.
 *
 * The hub measures every motor port's current; no encoder is needed for it. The reading is NOT
 * part of the bulk read (each one is its own hub transaction, a few ms), so it is read only while
 * the intake runs inward.
 *
 * Read only while the intake runs inward at INTAKE_SENSE_MIN_POWER or more, after
 * INTAKE_SENSE_SETTLE_S (a motor starting from rest draws near stall current), and a new verdict
 * must hold INTAKE_SENSE_DEBOUNCE_S. The threshold is midway between the empty and full currents,
 * so it is the two calibration readings that matter (V2Constants). Running the intake outward
 * forgets the verdict.
 *
 * Replaces MAINHORS26's IntakeBallDetector (velocity at or under a threshold) with current, with
 * the same debounce idea, and V1's IntakeLoadSensor (two motors' speed).
 */
public class IntakeCurrentSensor {

    private final DcMotorEx intake;
    private final ElapsedTime running;
    private final ElapsedTime candidateHeld;
    private final ElapsedTime sinceSample;
    private boolean sampled;
    /** SET BY HAND (2026-12-12): current is a separate Hub request; sample at most 20 Hz. */
    public static double SAMPLE_PERIOD_S = 0.05;
    /** CARRIED OVER: the existing filter alpha was defined per 50 Hz control loop. */
    private static final double FILTER_REFERENCE_S = 0.02;

    private boolean wasRunning;
    private double filteredAmps = Double.NaN;
    private Boolean full = null;        // null: not known yet
    private Boolean candidate = null;

    public IntakeCurrentSensor(DcMotorEx intake) {
        this(intake, ElapsedTime::new);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public IntakeCurrentSensor(DcMotorEx intake, Supplier<ElapsedTime> timers) {
        this.intake = intake;
        this.running = timers.get();
        this.candidateHeld = timers.get();
        this.sinceSample = timers.get();
    }

    /** Amps above which the intake counts as loaded: midway between empty and full. */
    public static double thresholdAmps() {
        return (V2Constants.INTAKE_EMPTY_AMPS + V2Constants.INTAKE_FULL_AMPS) / 2.0;
    }

    /** Once per loop, with the power the intake was just given (+ = pulling in). */
    public void update(double intakePower) {
        if (intakePower < -0.1) {           // ejecting: whatever was aboard is no longer known
            full = null;
            candidate = null;
        }
        boolean runningIn = intakePower >= V2Constants.INTAKE_SENSE_MIN_POWER;
        if (runningIn && !wasRunning) {
            running.reset();
            sampled = false;
            filteredAmps = Double.NaN;
            candidate = null;
        }
        wasRunning = runningIn;
        if (!runningIn) return;

        if (sampled && sinceSample.seconds() < SAMPLE_PERIOD_S) return;
        double sampleDt = sampled ? sinceSample.seconds() : FILTER_REFERENCE_S;
        sinceSample.reset();
        sampled = true;
        double amps = intake.getCurrent(CurrentUnit.AMPS);
        // Preserve the filter's time response when the sampling rate changes.
        double a = 1.0 - Math.pow(1.0 - V2Constants.INTAKE_SENSE_FILTER_ALPHA,
                sampleDt / FILTER_REFERENCE_S);
        filteredAmps = Double.isNaN(filteredAmps) ? amps : a * amps + (1 - a) * filteredAmps;
        if (running.seconds() < V2Constants.INTAKE_SENSE_SETTLE_S) return;

        boolean now = filteredAmps >= thresholdAmps();
        if (candidate == null || now != candidate) {
            candidate = now;
            candidateHeld.reset();
        } else if (candidateHeld.seconds() >= V2Constants.INTAKE_SENSE_DEBOUNCE_S) {
            full = candidate;
        }
    }

    /** True once four pollen have been seen pressing on the intake. */
    public boolean isFull() {
        return Boolean.TRUE.equals(full);
    }

    /** False until the intake has run long enough to judge. */
    public boolean hasReading() {
        return full != null;
    }

    /** The robot fired everything: not full until the intake says so again. */
    public void emptied() {
        full = false;
        candidate = null;
    }

    /** Filtered intake current, amps (0 until read), for telemetry and calibration. */
    public double amps() {
        return Double.isNaN(filteredAmps) ? 0.0 : filteredAmps;
    }
}
