package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Bench tuning of a servo position from two buttons: each press (not each loop it is held) of
 * "back" adds {@code step}, each press of "forward" takes it away, kept inside [0, 1] and rounded
 * to 0.001. V2TeleOp uses it in INIT for the flower bar's stowed position (dpad up / down).
 */
public class StowNudge {
    private final double step;
    private boolean backLast;
    private boolean forwardLast;

    /** {@code backHeld} / {@code forwardHeld}: the buttons' state now, so a press held at INIT does not count. */
    public StowNudge(double step, boolean backHeld, boolean forwardHeld) {
        this.step = step;
        this.backLast = backHeld;
        this.forwardLast = forwardHeld;
    }

    /** The position after this loop's buttons: {@code position} plus or minus one step on a new press. */
    public double update(double position, boolean back, boolean forward) {
        double delta = 0.0;
        if (back && !backLast) delta += step;
        if (forward && !forwardLast) delta -= step;
        backLast = back;
        forwardLast = forward;
        if (delta == 0.0) return position;
        return Math.max(0.0, Math.min(1.0, Math.round((position + delta) * 1000.0) / 1000.0));
    }
}
