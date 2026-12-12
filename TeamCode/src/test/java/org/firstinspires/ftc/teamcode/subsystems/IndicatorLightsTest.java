package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import org.horizon36596.simloop.fakehardware.FakeServo;
import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.junit.jupiter.api.Test;

/** Both RGB lights: purple by default, green only when ready to shoot, solid blue during a turret reset. */
class IndicatorLightsTest {

    private final FakeTimer clock = new FakeTimer();
    private final FakeServo light = new FakeServo();
    private final IndicatorLights lights = new IndicatorLights(SimElapsedTime.factory(clock), light);

    private void chainShows(double position, String why) {
        assertEquals(position, light.getPosition(), 1e-9, "light chain: " + why);
    }

    @Test
    void purpleUntilReadyToShootThenGreen() {
        chainShows(V2Constants.LIGHT_PURPLE, "default");
        lights.update(false);
        chainShows(V2Constants.LIGHT_PURPLE, "not ready to shoot");
        lights.update(true);
        chainShows(V2Constants.LIGHT_GREEN, "ready to shoot");
        lights.update(false);
        chainShows(V2Constants.LIGHT_PURPLE, "fired");
    }

    @Test
    void aResetHoldsSolidBlueThenGoesBack() {
        lights.showResetBlue();
        int blueOnsets = 0;
        boolean wasBlue = false;
        for (int i = 0; i < 100; i++) {            // 2 s at 50 Hz
            lights.update(false);
            boolean blue = light.getPosition() == V2Constants.LIGHT_BLUE;
            if (blue && !wasBlue) blueOnsets++;
            wasBlue = blue;
            if (i < 44) chainShows(V2Constants.LIGHT_BLUE, "uninterrupted reset blue");
            clock.advance(0.02);
        }
        assertEquals(1, blueOnsets, "one continuous blue hold");
        assertFalse(lights.isResetting());
        chainShows(V2Constants.LIGHT_PURPLE, "back to purple after the reset hold");
    }

    @Test
    void afterTheResetAReadyRobotShowsGreen() {
        lights.showResetBlue();
        for (int i = 0; i < 100; i++) {
            lights.update(true);
            clock.advance(0.02);
        }
        chainShows(V2Constants.LIGHT_GREEN, "ready after the reset");
    }


    @Test
    void aFaultOverridesReadyAndFullUntilCleared() {
        lights.setFault(true);
        lights.update(true);
        chainShows(V2Constants.LIGHT_RED, "fault overrides ready");
        clock.advance(1);
        lights.setFault(false);
        lights.update(false);
        chainShows(V2Constants.LIGHT_PURPLE, "fault cleared and not ready");
    }

    @Test void steadyPurpleUntilReadyThenSteadyGreen() {
        lights.updateTeleop(false, false, false);
        chainShows(0.722, "not ready");
        for (int i = 0; i < 50; i++) {
            lights.updateTeleop(true, false, false);
            chainShows(0.5, "ready stays green, no shot flash");
        }
        lights.updateTeleop(false, false, false);
        chainShows(0.722, "no longer ready");
    }
    @Test void endgameReminderReturnsToFullAndFaultOverridesIt() {
        lights.endgameReminder();
        lights.updateTeleop(true, false, false);
        chainShows(0.388, "endgame yellow");
        lights.updateTeleop(true, true, false);
        chainShows(0.277, "fault above endgame");
        for (int i = 0; i < 80; i++) {
            clock.advance(0.02);
            lights.updateTeleop(true, false, false);
            chainShows(0.388, "endgame holds yellow with no off pulses");
        }
        clock.advance(2);
        lights.updateTeleop(true, false, false);
        chainShows(0.5, "ready green resumes");
    }
    @Test void bothFaultsStaySolidRedWithoutOffPulses() {
        for (boolean shooter : new boolean[] {true, false}) {

            for (int i = 0; i < 120; i++) {
                lights.updateTeleop(false, shooter, !shooter);
                chainShows(0.277, "fault stays red throughout the diagnostic interval");
                clock.advance(0.02);
            }

        }
    }

}
