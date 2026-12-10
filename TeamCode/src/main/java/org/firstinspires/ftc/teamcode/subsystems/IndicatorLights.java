package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.Supplier;

/**
 * The V2 robot's two goBILDA RGB indicator lights. A light reads a servo signal and turns it into
 * a colour, so each is configured and driven as a plain Servo. Both always show the same colour,
 * the first of these that applies:
 *   BLUE x3 blink .. the turret is resetting (started by {@link #blinkBlue()})
 *   RED ............ something stops the shot: a shooter fault or an invalid pose ({@link #setFault})
 *   WHITE flash .... the shot just became READY ({@link #flashWhite()}, LIGHT_READY_FLASH_S)
 *   GREEN .......... four pollen aboard (the intake current says FULL)
 *   PURPLE ......... otherwise (fewer than four pollen, or not known yet)
 */
public class IndicatorLights {

    private final Servo[] lights;
    private final ElapsedTime blinkTimer;
    private final ElapsedTime flashTimer;
    private boolean blinking = false;
    private boolean flashing = false;
    private boolean fault = false;
    private double shown = Double.NaN;

    public IndicatorLights(Servo... lights) {
        this(ElapsedTime::new, lights);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public IndicatorLights(Supplier<ElapsedTime> timers, Servo... lights) {
        this.lights = lights;
        this.blinkTimer = timers.get();
        this.flashTimer = timers.get();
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

    /** Red while true: set every loop by the teleop (the auto never sets it). */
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

    /** Each side its own colour (INIT's boot show, StartupShow); the next {@link #update} takes
     *  both lights back. With one light only, it shows the right side's colour. */
    public void showSides(double left, double right) {
        shown = Double.NaN;   // so update() writes again after the show
        if (lights.length == 0) return;
        lights[0].setPosition(left);
        lights[lights.length - 1].setPosition(right);
    }

    /** The servo position both lights were last given. */
    public double shownPosition() {
        return shown;
    }

    private void show(double position) {
        if (position == shown) return;   // one hub write per change, not per loop
        shown = position;
        for (Servo light : lights) light.setPosition(position);
    }
}
