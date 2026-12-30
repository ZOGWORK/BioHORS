package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.Supplier;

/**
 * The V2 robot's daisy-chained goBILDA RGB indicator lights. The chain shares one PWM signal
 * and one plain Servo named light in the hardware map. Every light shows the same colour.
 * The first of these that applies:
 *   PURPLE / YELLOW  the last LIGHT_PARK_BLINK_S of teleop, LIGHT_PARK_BLINK_STEP_S each, purple first:
 *                    time to park (the team, 2026-12-13); nothing else shows then
 *   BLUE steady .... LIGHT_RESET_HOLD_S after an X reset ({@link #showResetBlue()}); wins over red
 *   RED ............ something is badly wrong: a shooter fault, a jammed turret or an invalid pose ({@link #setFault},
 *                    or updateTeleop's flags)
 *   GREEN x2 ....... a teleop volley that fired at speed: green, purple, green, purple,
 *                    LIGHT_SHOT_BLINK_STEP_S each ({@link #showShotBlink()}), then the rest of this list
 *   GREEN .......... ready to shoot, and nothing else (the caller decides: teleop's READY with
 *                    four pollen aboard, the auto's volley ready or firing)
 *   PURPLE ......... otherwise, also at the start (INIT with the pre-match check passing)
 * The start of the endgame never changes the light (teleop rumbles for it). The lights' brightness cannot be set (goBILDA: the PWM signal only picks the colour).
 */
public class IndicatorLights {

    private final Servo light;
    private final ElapsedTime resetTimer;
    private final ElapsedTime shotTimer;
    private boolean resetting = false;
    private boolean shotBlinking = false;
    private boolean fault = false;
    private boolean turretJam = false;
    private double shown = Double.NaN;

    public IndicatorLights(Servo light) {
        this(ElapsedTime::new, light);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public IndicatorLights(Supplier<ElapsedTime> timers, Servo light) {
        this.light = light;
        this.resetTimer = timers.get();
        this.shotTimer = timers.get();
        show(V2Constants.LIGHT_PURPLE);
    }

    /** Hold blue for LIGHT_RESET_HOLD_S after a reset (restarts the hold if already resetting). */
    public void showResetBlue() {
        resetting = true;
        resetTimer.reset();
    }

    /** A teleop volley just fired at speed: blink green twice (restarts the blink if already blinking). */
    public void showShotBlink() {
        shotBlinking = true;
        shotTimer.reset();
    }

    /** True while the reset blue is held. The light only: the turret keeps its own reset hold. */
    public boolean isResetting() {
        return resetting;
    }

    /** Red while true: set by teleop INIT and the auto when the shooter or pose is faulted. */
    public void setFault(boolean fault) {
        this.fault = fault;
    }

    /** Red while true, in every OpMode: the turret's servo was let go (BioHorsV2Robot sets it every loop). */
    public void setTurretJam(boolean jam) {
        turretJam = jam;
    }

    /** Auto and INIT, every loop: blue reset, then red fault, then green if ready, else purple. */
    public void update(boolean readyToShoot) {
        if (showingResetBlue()) return;
        if (fault || turretJam) {
            show(V2Constants.LIGHT_RED);
            return;
        }
        show(readyToShoot ? V2Constants.LIGHT_GREEN : V2Constants.LIGHT_PURPLE);
    }

    /** Teleop, every loop: blue reset (wins over a fault), then red fault, then green if ready, else purple. */
    public void updateTeleop(boolean ready, boolean shooterFault, boolean poseFault) {
        updateTeleop(ready, shooterFault, poseFault, Double.POSITIVE_INFINITY);
    }

    /**
     * Teleop, every loop, with the seconds left: in the last LIGHT_PARK_BLINK_S the park blink, purple
     * then yellow, LIGHT_PARK_BLINK_STEP_S each, over everything else (a reset's blue still ends on
     * time underneath); before it, as {@link #updateTeleop(boolean, boolean, boolean)}.
     */
    public void updateTeleop(boolean ready, boolean shooterFault, boolean poseFault, double secondsLeft) {
        if (secondsLeft > 0 && secondsLeft <= V2Constants.LIGHT_PARK_BLINK_S) {
            if (resetting && resetTimer.seconds() >= V2Constants.LIGHT_RESET_HOLD_S) resetting = false;
            double into = V2Constants.LIGHT_PARK_BLINK_S - secondsLeft;
            long step = (long) Math.floor(into / Math.max(1e-3, V2Constants.LIGHT_PARK_BLINK_STEP_S));
            show(step % 2 == 0 ? V2Constants.LIGHT_PURPLE : V2Constants.LIGHT_YELLOW);
            return;
        }
        if (showingResetBlue()) return;
        if (shooterFault || poseFault || turretJam) {
            show(V2Constants.LIGHT_RED);
            return;
        }
        if (shotBlinking) {
            long step = (long) Math.floor(shotTimer.seconds() / Math.max(1e-3, V2Constants.LIGHT_SHOT_BLINK_STEP_S));
            if (step < 4) {               // two blinks: green, purple, green, purple
                show(step % 2 == 0 ? V2Constants.LIGHT_GREEN : V2Constants.LIGHT_PURPLE);
                return;
            }
            shotBlinking = false;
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
