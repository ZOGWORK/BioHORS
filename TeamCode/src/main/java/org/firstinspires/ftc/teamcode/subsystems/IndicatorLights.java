package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.Supplier;

/**
 * The V2 robot's daisy-chained goBILDA RGB indicator lights. The chain shares one PWM signal
 * and one plain Servo named light in the hardware map. Every light shows the same colour.
 * Four colours only (the team, 2026-12-12), the first of these that applies:
 *   BLUE steady .... LIGHT_RESET_HOLD_S after an X reset ({@link #showResetBlue()}); wins over red
 *   RED ............ something is badly wrong: a shooter fault or an invalid pose ({@link #setFault},
 *                    or updateTeleop's flags)
 *   GREEN .......... ready to shoot, and nothing else (the caller decides: teleop's READY, the
 *                    auto's volley ready or firing)
 *   PURPLE ......... otherwise, also at the start (INIT with the pre-match check passing)
 * The hopper being full and the endgame never change the light (teleop rumbles for both).
 */
public class IndicatorLights {

    private final Servo light;
    private final ElapsedTime resetTimer;
    private boolean resetting = false;
    private boolean fault = false;
    private double shown = Double.NaN;

    public IndicatorLights(Servo light) {
        this(ElapsedTime::new, light);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public IndicatorLights(Supplier<ElapsedTime> timers, Servo light) {
        this.light = light;
        this.resetTimer = timers.get();
        show(V2Constants.LIGHT_PURPLE);
    }

    /** Hold blue for LIGHT_RESET_HOLD_S after a reset (restarts the hold if already resetting). */
    public void showResetBlue() {
        resetting = true;
        resetTimer.reset();
    }

    /** True while the reset blue is held. The light only: the turret keeps its own reset hold. */
    public boolean isResetting() {
        return resetting;
    }

    /** Red while true: set by teleop INIT and the auto when the shooter or pose is faulted. */
    public void setFault(boolean fault) {
        this.fault = fault;
    }

    /** Auto and INIT, every loop: blue reset, then red fault, then green if ready, else purple. */
    public void update(boolean readyToShoot) {
        if (showingResetBlue()) return;
        if (fault) {
            show(V2Constants.LIGHT_RED);
            return;
        }
        show(readyToShoot ? V2Constants.LIGHT_GREEN : V2Constants.LIGHT_PURPLE);
    }

    /** Teleop, every loop: blue reset (wins over a fault), then red fault, then green if ready, else purple. */
    public void updateTeleop(boolean ready, boolean shooterFault, boolean poseFault) {
        if (showingResetBlue()) return;
        if (shooterFault || poseFault) {
            show(V2Constants.LIGHT_RED);
            return;
        }
        show(ready ? V2Constants.LIGHT_GREEN : V2Constants.LIGHT_PURPLE);
    }

    /** Shows blue and returns true while the reset hold lasts; ends the hold after it. */
    private boolean showingResetBlue() {
        if (!resetting) return false;
        if (resetTimer.seconds() < V2Constants.LIGHT_RESET_HOLD_S) {
            show(V2Constants.LIGHT_BLUE);
            return true;
        }
        resetting = false;
        return false;
    }

    /** The PWM position last sent to the whole light chain. */
    public double shownPosition() {
        return shown;
    }

    private void show(double position) {
        if (position == shown) return;   // one hub write per change, not per loop
        shown = position;
        light.setPosition(position);
    }
}
