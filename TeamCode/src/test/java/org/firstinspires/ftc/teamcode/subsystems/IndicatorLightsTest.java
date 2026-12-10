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
    private final FakeServo light = new FakeServo();
    private final IndicatorLights lights = new IndicatorLights(SimElapsedTime.factory(clock), light);

    private void chainShows(double position, String why) {
        assertEquals(position, light.getPosition(), 1e-9, "light chain: " + why);
    }

    @Test
    void purpleUntilFourPollenThenGreen() {
        chainShows(V2Constants.LIGHT_PURPLE, "default");
        lights.update(false);
        chainShows(V2Constants.LIGHT_PURPLE, "fewer than four");
        lights.update(true);
        chainShows(V2Constants.LIGHT_GREEN, "four aboard");
        lights.update(false);
        chainShows(V2Constants.LIGHT_PURPLE, "fired");
    }

    @Test
    void aResetBlinksBlueThreeTimesThenGoesBack() {
        lights.blinkBlue();
        int blueOnsets = 0;
        boolean wasBlue = false;
        for (int i = 0; i < 100; i++) {            // 2 s at 50 Hz
            lights.update(false);
            boolean blue = light.getPosition() == V2Constants.LIGHT_BLUE;
            if (blue && !wasBlue) blueOnsets++;
            wasBlue = blue;
            clock.advance(0.02);
        }
        assertEquals(3, blueOnsets, "three separate blue blinks");
        assertFalse(lights.isBlinking());
        chainShows(V2Constants.LIGHT_PURPLE, "back to purple after the blinks");
    }

    @Test
    void afterTheBlinkAFullRobotShowsGreen() {
        lights.blinkBlue();
        for (int i = 0; i < 100; i++) {
            lights.update(true);
            clock.advance(0.02);
        }
        chainShows(V2Constants.LIGHT_GREEN, "full after the reset");
    }

    @Test
    void readyFlashOverridesFullThenReturnsToGreen() {
        lights.update(true);
        lights.flashWhite();
        lights.update(true);
        chainShows(V2Constants.LIGHT_WHITE, "ready flash overrides full");
        clock.advance(V2Constants.LIGHT_READY_FLASH_S + 0.02);
        lights.update(true);
        chainShows(V2Constants.LIGHT_GREEN, "full after the flash");
    }

    @Test
    void aFaultOverridesReadyAndFullUntilCleared() {
        lights.flashWhite();
        lights.setFault(true);
        lights.update(true);
        chainShows(V2Constants.LIGHT_RED, "fault overrides ready and full");
        clock.advance(V2Constants.LIGHT_READY_FLASH_S + 0.02);
        lights.setFault(false);
        lights.update(false);
        chainShows(V2Constants.LIGHT_PURPLE, "fault cleared and not full");
    }

}
