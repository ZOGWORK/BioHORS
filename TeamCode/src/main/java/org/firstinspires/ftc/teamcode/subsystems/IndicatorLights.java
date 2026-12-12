package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.Supplier;

/**
 * The V2 robot's daisy-chained goBILDA RGB indicator lights. The chain shares one PWM signal
 * and one plain Servo named light in the hardware map. Every light shows the same colour.
 * GREEN means ONLY "ready to shoot" (the team, 2026-12-12), in teleop and in the auto.
 *
 * {@link #update} (auto, INIT), the first of these that applies:
 *   BLUE steady .... the turret is resetting ({@link #showResetBlue()}, LIGHT_RESET_HOLD_S)
 *   RED ............ a shooter fault or an invalid pose ({@link #setFault})
 *   GREEN .......... ready to shoot (the caller decides: the auto's volley is ready or firing)
 *   PURPLE ......... otherwise
 * {@link #updateTeleop}: RED fault, then BLUE reset, then YELLOW endgame reminder
 * ({@link #endgameReminder()}, LIGHT_ENDGAME_HOLD_S), then GREEN ready to shoot, then PURPLE.
 * The hopper being full never changes the light (teleop rumbles for it).
 */
public class IndicatorLights {

    private final Servo light;
    private final ElapsedTime resetTimer;
    private boolean resetting = false;
    private boolean fault = false;
    private final ElapsedTime noticeTimer;
    private boolean notice;
    private double shown = Double.NaN;

    public IndicatorLights(Servo light) {
        this(ElapsedTime::new, light);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public IndicatorLights(Supplier<ElapsedTime> timers, Servo light) {
        this.light = light;
        this.resetTimer = timers.get();
        this.noticeTimer = timers.get();
        show(V2Constants.LIGHT_PURPLE);
    }

    /** Hold blue during a reset (restarts the hold if already resetting). */
    public void showResetBlue() {
        resetting = true;
        resetTimer.reset();
    }

    public boolean isResetting() {
        return resetting;
    }

    /** Red while true: set by teleop and auto when the shooter or pose is faulted. */
    public void setFault(boolean fault) {
        this.fault = fault;
    }

    /** Call every loop: the colour from the list in the class comment; green only when ready. */
    public void update(boolean readyToShoot) {
        if (resetting) {
            if (resetTimer.seconds() < V2Constants.LIGHT_RESET_HOLD_S) {
                show(V2Constants.LIGHT_BLUE);
                return;
            }
            resetting = false;
        }
        if (fault) {
            show(V2Constants.LIGHT_RED);
            return;
        }
        show(readyToShoot ? V2Constants.LIGHT_GREEN : V2Constants.LIGHT_PURPLE);
    }

    /** A brief endgame light reminder; existing gamepad reminders remain unchanged. */
    public void endgameReminder() {
        notice = true;
        noticeTimer.reset();
    }

    /** Teleop: steady green when ready, purple otherwise; retain only non-shooting reminders. */
    public void updateTeleop(boolean ready,
                             boolean shooterFault, boolean poseFault) {
        if (shooterFault || poseFault) {
            show(V2Constants.LIGHT_RED);
            return;
        }
        if (resetting) { update(ready); return; }
        if (notice && noticeTimer.seconds() < V2Constants.LIGHT_ENDGAME_HOLD_S) {
            show(V2Constants.LIGHT_YELLOW);
            return;
        }
        notice = false;
        show(ready ? V2Constants.LIGHT_GREEN : V2Constants.LIGHT_PURPLE);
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
