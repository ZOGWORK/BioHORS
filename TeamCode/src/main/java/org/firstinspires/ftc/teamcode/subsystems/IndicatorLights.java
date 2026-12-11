package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.Supplier;

/**
 * The V2 robot's daisy-chained goBILDA RGB indicator lights. The chain shares one PWM signal
 * and one plain Servo named light in the hardware map. Every light shows the same colour,
 * the first of these that applies:
 *   BLUE x3 blink .. the turret is resetting (started by {@link #blinkBlue()})
 *   RED ............ a shooter fault or an invalid pose ({@link #setFault})
 *   WHITE flash .... the shot just became READY ({@link #flashWhite()}, LIGHT_READY_FLASH_S)
 *   GREEN .......... four pollen aboard (the intake current says FULL)
 *   PURPLE ......... otherwise (fewer than four pollen, or not known yet)
 */
public class IndicatorLights {

    private final Servo light;
    private final ElapsedTime blinkTimer;
    private final ElapsedTime flashTimer;
    private boolean blinking = false;
    private boolean flashing = false;
    private boolean fault = false;
    private final ElapsedTime noticeTimer;
    private boolean notice;
    private int diagnosticCode;
    private double faultStartedSeconds;
    private double shown = Double.NaN;

    public IndicatorLights(Servo light) {
        this(ElapsedTime::new, light);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public IndicatorLights(Supplier<ElapsedTime> timers, Servo light) {
        this.light = light;
        this.blinkTimer = timers.get();
        this.flashTimer = timers.get();
        this.noticeTimer = timers.get();
        show(V2Constants.LIGHT_PURPLE);
    }

    /** Start the three blue blinks (restarts them if already blinking). */
    public void blinkBlue() {
        blinking = true;
        blinkTimer.reset();
    }

    public boolean isBlinking() {
        return blinking;
    }

    /** Red while true: set by teleop and auto when the shooter or pose is faulted. */
    public void setFault(boolean fault) {
        this.fault = fault;
    }

    /** One short white flash (restarts it if already flashing). */
    public void flashWhite() {
        flashing = true;
        flashTimer.reset();
    }

    /** Call every loop: the colour from the list in the class comment. */
    public void update(boolean full) {
        if (blinking) {
            double period = V2Constants.LIGHT_BLINK_ON_S + V2Constants.LIGHT_BLINK_OFF_S;
            double t = blinkTimer.seconds();
            if (t < V2Constants.LIGHT_BLINK_COUNT * period) {
                show(t % period < V2Constants.LIGHT_BLINK_ON_S ? V2Constants.LIGHT_BLUE : V2Constants.LIGHT_OFF);
                return;
            }
            blinking = false;
        }
        if (fault) {
            show(V2Constants.LIGHT_RED);
            return;
        }
        if (flashing && flashTimer.seconds() < V2Constants.LIGHT_READY_FLASH_S) {
            show(V2Constants.LIGHT_WHITE);
            return;
        }
        flashing = false;
        show(full ? V2Constants.LIGHT_GREEN : V2Constants.LIGHT_PURPLE);
    }

    /** A brief endgame light reminder; existing gamepad reminders remain unchanged. */
    public void endgameReminder() {
        notice = true;
        noticeTimer.reset();
    }

    /** Teleop-only overlay; auto retains its existing solid fault and volley colours. */
    public void updateTeleop(boolean full, boolean collecting, boolean spinning,
                             boolean shooterFault, boolean poseFault, double matchSeconds) {
        // SET BY HAND (the team, 2026-12-10): 0.3 s pulses, 2.4 s diagnostic groups.
        int code = shooterFault ? 1 : poseFault ? 2 : 0;
        if (code != diagnosticCode) faultStartedSeconds = matchSeconds;
        diagnosticCode = code;
        if (code != 0) {
            int pulses = code;
            double t = (matchSeconds - faultStartedSeconds) % 2.4;
            show(t < pulses * 0.6 && t % 0.6 < 0.3 ? V2Constants.LIGHT_RED : V2Constants.LIGHT_OFF);
            return;
        }
        if (blinking) { update(full); return; }
        if (notice && noticeTimer.seconds() < 1.8) {
            show(noticeTimer.seconds() % 0.6 < 0.3 ? V2Constants.LIGHT_YELLOW : V2Constants.LIGHT_OFF);
            return;
        }
        notice = false;
        if (flashing && flashTimer.seconds() < V2Constants.LIGHT_READY_FLASH_S) { update(full); return; }
        if (full) show(V2Constants.LIGHT_GREEN);
        else if (spinning) show(V2Constants.LIGHT_ORANGE);
        else show(collecting ? V2Constants.LIGHT_BLUE : V2Constants.LIGHT_PURPLE);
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
