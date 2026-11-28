package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import org.horizon36596.simloop.fakehardware.FakeServo;
import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.junit.jupiter.api.Test;

/** Both RGB lights: purple by default, green when full, three blue blinks on a turret reset. */
class IndicatorLightsTest {

    private final FakeTimer clock = new FakeTimer();
    private final FakeServo left = new FakeServo();
    private final FakeServo right = new FakeServo();
    private final IndicatorLights lights = new IndicatorLights(SimElapsedTime.factory(clock), left, right);

    private void bothShow(double position, String why) {
        assertEquals(position, left.getPosition(), 1e-9, "left: " + why);
        assertEquals(position, right.getPosition(), 1e-9, "right: " + why);
    }

    @Test
    void purpleUntilFourPollenThenGreen() {
        bothShow(V2Constants.LIGHT_PURPLE, "default");
        lights.update(false);
        bothShow(V2Constants.LIGHT_PURPLE, "fewer than four");
        lights.update(true);
        bothShow(V2Constants.LIGHT_GREEN, "four aboard");
        lights.update(false);
        bothShow(V2Constants.LIGHT_PURPLE, "fired");
    }

    @Test
    void aResetBlinksBlueThreeTimesThenGoesBack() {
        lights.blinkBlue();
        int blueOnsets = 0;
        boolean wasBlue = false;
        for (int i = 0; i < 100; i++) {            // 2 s at 50 Hz
            lights.update(false);
            boolean blue = left.getPosition() == V2Constants.LIGHT_BLUE;
            assertEquals(left.getPosition(), right.getPosition(), 1e-9, "both lights blink together");
            if (blue && !wasBlue) blueOnsets++;
            wasBlue = blue;
            clock.advance(0.02);
        }
        assertEquals(3, blueOnsets, "three separate blue blinks");
        assertFalse(lights.isBlinking());
        bothShow(V2Constants.LIGHT_PURPLE, "back to purple after the blinks");
    }

    @Test
    void afterTheBlinkAFullRobotShowsGreen() {
        lights.blinkBlue();
        for (int i = 0; i < 100; i++) {
            lights.update(true);
            clock.advance(0.02);
        }
        bothShow(V2Constants.LIGHT_GREEN, "full after the reset");
    }
}
