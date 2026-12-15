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
        for (int i = 0; i < 300; i++) {            // 6 s at 50 Hz
            lights.update(false);
            boolean blue = light.getPosition() == V2Constants.LIGHT_BLUE;
            if (blue && !wasBlue) blueOnsets++;
            wasBlue = blue;
            // SET BY HAND (the team, 2026-12-12): blue for 5 s, written out so a changed hold shows.
            if (i < 249) chainShows(V2Constants.LIGHT_BLUE, "uninterrupted reset blue at " + i * 0.02 + " s");
            clock.advance(0.02);
        }
        assertEquals(1, blueOnsets, "one continuous blue hold");
        assertFalse(lights.isResetting());
        chainShows(V2Constants.LIGHT_PURPLE, "back to purple after the reset hold");
    }

    /** The shot blink (the team, 2026-12-14): green, purple, green, purple, 0.15 s each (written out
     *  on purpose), then whatever the robot is: purple when not ready. A fault still wins. */
    @Test
    void theShotBlinksGreenTwiceThenGoesBack() {
        lights.showShotBlink();
        double[] want = {V2Constants.LIGHT_GREEN, V2Constants.LIGHT_PURPLE,
                V2Constants.LIGHT_GREEN, V2Constants.LIGHT_PURPLE};
        for (int i = 0; i < 40; i++) {             // 0.8 s at 50 Hz
            lights.updateTeleop(false, false, false);
            double t = i * 0.02;
            if (Math.abs(t / 0.15 - Math.round(t / 0.15)) > 0.01) {   // skip a loop on a step's edge
                int step = (int) Math.floor(t / 0.15);
                chainShows(step < 4 ? want[step] : V2Constants.LIGHT_PURPLE, "shot blink at " + t + " s");
            }
            clock.advance(0.02);
        }
        lights.showShotBlink();
        lights.updateTeleop(false, true, false);
        chainShows(V2Constants.LIGHT_RED, "a fault wins over the shot blink");
    }

    @Test
    void afterTheResetAReadyRobotShowsGreen() {
        lights.showResetBlue();
        for (int i = 0; i < 300; i++) {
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
    /** Blue wins (the team, 2026-12-12): an X reset during a fault shows blue for the hold, then red. */
    @Test void resetBlueWinsOverAFaultThenRedReturns() {
        lights.updateTeleop(true, true, false);
        chainShows(V2Constants.LIGHT_RED, "shooter fault");
        lights.showResetBlue();
        for (int i = 0; i < 245; i++) {            // 4.9 s of the 5 s hold
            lights.updateTeleop(true, true, true);
            chainShows(V2Constants.LIGHT_BLUE, "reset blue over both faults at " + i * 0.02 + " s");
            clock.advance(0.02);
        }
        clock.advance(0.2);
        lights.updateTeleop(true, true, false);
        chainShows(V2Constants.LIGHT_RED, "red again after the hold");
        lights.setFault(true);
        lights.showResetBlue();
        lights.update(true);
        chainShows(V2Constants.LIGHT_BLUE, "the auto / INIT update: blue over a fault too");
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
