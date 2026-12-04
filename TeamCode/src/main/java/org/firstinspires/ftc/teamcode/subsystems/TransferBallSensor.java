package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.Supplier;

/**
 * V2: tells whether ANY pollen is aboard (one is enough) from the transfer motor's encoder.
 *
 * The gate is closed except while firing, so a pollen in the transfer is pushed against it while
 * the transfer runs inward, and the transfer slows. An empty transfer turns at close to its free
 * speed. The reading is the transfer's speed as a fraction of its empty speed at that power
 * (TRANSFER_EMPTY_TICKS_PER_S); under TRANSFER_LOADED_SPEED_FRACTION counts as loaded.
 *
 * Read only while the transfer runs inward at INTAKE_SENSE_MIN_POWER or more, after
 * INTAKE_SENSE_SETTLE_S (a motor starting from rest is slow for a moment), smoothed by
 * INTAKE_SENSE_FILTER_ALPHA, and a new verdict must hold INTAKE_SENSE_DEBOUNCE_S: the same timing
 * as IntakeCurrentSensor. While the transfer is not running inward the last verdict stands.
 * {@link #emptied()} after firing; running the transfer outward forgets the verdict.
 *
 * A stand-in until a sensor is fitted: how much a real pollen slows the transfer is not measured
 * (V2Constants.TRANSFER_* are PLACEHOLDERs; calibrate from the teleop's "Transfer speed" line).
 */
public class TransferBallSensor {

    private final DcMotorEx transfer;
    private final ElapsedTime running;
    private final ElapsedTime candidateHeld;

    private boolean wasRunning;
    private double filteredFraction = Double.NaN;
    private Boolean loaded = null;      // null: not known yet
    private Boolean candidate = null;

    public TransferBallSensor(DcMotorEx transfer) {
        this(transfer, ElapsedTime::new);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public TransferBallSensor(DcMotorEx transfer, Supplier<ElapsedTime> timers) {
        this.transfer = transfer;
        this.running = timers.get();
        this.candidateHeld = timers.get();
    }

    /** Once per loop, with the power the transfer was just given (+ = toward the shooter). */
    public void update(double transferPower) {
        if (transferPower < -0.1) {          // running out: whatever was aboard is no longer known
            loaded = null;
            candidate = null;
        }
        if (transferPower < V2Constants.INTAKE_SENSE_MIN_POWER) {
            wasRunning = false;
            filteredFraction = Double.NaN;
            return;
        }
        if (!wasRunning) {
            wasRunning = true;
            running.reset();
        }
        if (running.seconds() < V2Constants.INTAKE_SENSE_SETTLE_S) return;

        double fraction = transfer.getVelocity() / (transferPower * V2Constants.TRANSFER_EMPTY_TICKS_PER_S);
        filteredFraction = Double.isNaN(filteredFraction) ? fraction
                : filteredFraction + V2Constants.INTAKE_SENSE_FILTER_ALPHA * (fraction - filteredFraction);

        boolean now = filteredFraction < V2Constants.TRANSFER_LOADED_SPEED_FRACTION;
        if (candidate == null || candidate != now) {
            candidate = now;
            candidateHeld.reset();
        }
        if (candidateHeld.seconds() >= V2Constants.INTAKE_SENSE_DEBOUNCE_S) loaded = candidate;
    }

    /** Everything aboard was just fired. */
    public void emptied() {
        loaded = false;
        candidate = null;
    }

    /** At least one pollen aboard, as far as the transfer can tell. False when not known. */
    public boolean anyAboard() {
        return Boolean.TRUE.equals(loaded);
    }

    /** Null until the transfer has run inward long enough to tell. */
    public Boolean loaded() {
        return loaded;
    }

    /** The last smoothed speed fraction (1 = empty speed), NaN while not reading. For calibration. */
    public double speedFraction() {
        return filteredFraction;
    }
}
