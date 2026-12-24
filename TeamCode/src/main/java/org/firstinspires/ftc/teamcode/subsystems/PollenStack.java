package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.Supplier;

/**
 * Tells when 2 and when 3 pollen are aboard while the driver collects, so the transfer stops
 * pushing a stack that has nowhere to go (the team, 2026-12-24: save the battery). A stalled transfer
 * draws the most current of anything that is not moving the robot.
 *
 *   - 2 aboard: the transfer, at full power, has slowed under STACK_TWO_SPEED_FRACTION of its empty
 *     speed at this battery voltage. From then on it runs at STACK_TWO_TRANSFER_POWER.
 *   - 3 aboard: 2 are known, and the intake draws STACK_THREE_INTAKE_AMPS or more (the third pollen
 *     reaches back to its rollers). From then on the transfer is off; the intake still takes a fourth.
 *
 * Each must hold STACK_HOLD_S, so a pollen passing through is not counted. A verdict stays until
 * {@link #emptied()} (fired) or the intake is run outward. Only the collecting power is limited: the
 * volley and an open gate feed at their own power.
 */
public class PollenStack {

    /** PLACEHOLDER: a motor pushing outward harder than this is throwing the pollen out. */
    private static final double OUTWARD_POWER = -0.1;
    /** SPEC: the battery's nominal voltage, used while no reading is known. */
    private static final double NOMINAL_VOLTS = 12.0;
    /** PLACEHOLDER: a reading at or under this is not a real battery. */
    private static final double MIN_REAL_VOLTS = 1.0;

    private final ElapsedTime collecting, twoHeld, threeHeld;
    private boolean wasCollecting, twoSeen, threeSeen;
    private boolean two, three;

    public PollenStack() {
        this(ElapsedTime::new);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public PollenStack(Supplier<ElapsedTime> timers) {
        collecting = timers.get();
        twoHeld = timers.get();
        threeHeld = timers.get();
    }

    /**
     * Once per loop, with what the motors were just given and what they read.
     *
     * @param intakePower        + = pulling in
     * @param transferPower      + = toward the shooter
     * @param transferTicksPerS  the transfer's encoder speed
     * @param batteryVolts       NaN when unknown (then 12 V)
     * @param intakeAmps         the intake's smoothed current (IntakeCurrentSensor)
     */
    public void update(double intakePower, double transferPower, double transferTicksPerS, double batteryVolts,
                       double intakeAmps) {
        if (intakePower < OUTWARD_POWER || transferPower < OUTWARD_POWER) emptied();   // thrown out: start again
        boolean in = intakePower >= V2Constants.INTAKE_SENSE_MIN_POWER;
        if (in && !wasCollecting) collecting.reset();
        wasCollecting = in;
        if (!in || collecting.seconds() < V2Constants.INTAKE_SENSE_SETTLE_S) {
            twoSeen = false;
            threeSeen = false;
            return;
        }
        if (!two && transferPower >= V2Constants.INTAKE_SENSE_MIN_POWER) {
            double volts = batteryVolts > MIN_REAL_VOLTS ? batteryVolts : NOMINAL_VOLTS;
            double fraction = transferTicksPerS / (transferPower * volts * V2Constants.TRANSFER_EMPTY_TICKS_PER_S_PER_VOLT);
            boolean now = fraction < V2Constants.STACK_TWO_SPEED_FRACTION;
            if (now && !twoSeen) twoHeld.reset();
            twoSeen = now;
            two = now && twoHeld.seconds() >= V2Constants.STACK_HOLD_S;
        }
        if (two && !three) {
            boolean now = intakeAmps >= V2Constants.STACK_THREE_INTAKE_AMPS;
            if (now && !threeSeen) threeHeld.reset();
            threeSeen = now;
            three = now && threeHeld.seconds() >= V2Constants.STACK_HOLD_S;
        }
    }

    /** The transfer's power while collecting, given what is aboard. */
    public double transferCollectPower() {
        if (!V2Constants.TRANSFER_SAVER_ENABLED || !two) return V2Constants.TRANSFER_INTAKE_POWER;
        return three ? 0.0 : V2Constants.STACK_TWO_TRANSFER_POWER;
    }

    /** Everything aboard was fired or thrown out. */
    public void emptied() {
        two = false;
        three = false;
        twoSeen = false;
        threeSeen = false;
    }

    /** 0 (fewer than 2, or not known), 2 or 3 (3 or more). */
    public int atLeast() {
        return three ? 3 : two ? 2 : 0;
    }
}
