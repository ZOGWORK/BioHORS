package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.Supplier;

/**
 * The V2 robot's two goBILDA RGB indicator lights. A light reads a servo signal and turns it into
 * a colour, so each is configured and driven as a plain Servo. Both always show the same colour:
 *   PURPLE ......... normally (fewer than four pollen, or not known yet)
 *   GREEN .......... four pollen aboard (the intake current says FULL)
 *   BLUE x3 blink .. the turret is resetting (started by {@link #blinkBlue()}), then back to the above
 */
public class IndicatorLights {

    private final Servo[] lights;
    private final ElapsedTime blinkTimer;
    private boolean blinking = false;
    private double shown = Double.NaN;

    public IndicatorLights(Servo... lights) {
        this(ElapsedTime::new, lights);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public IndicatorLights(Supplier<ElapsedTime> timers, Servo... lights) {
        this.lights = lights;
        this.blinkTimer = timers.get();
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

    /** Call every loop: the blink if one is running, else green when full and purple otherwise. */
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
        show(full ? V2Constants.LIGHT_GREEN : V2Constants.LIGHT_PURPLE);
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
