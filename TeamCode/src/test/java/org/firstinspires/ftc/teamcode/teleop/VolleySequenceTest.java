package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.junit.jupiter.api.Test;

/** The Y volley's phases on a simulated clock: spin-up timeout, fire window length, cancel. */
class VolleySequenceTest {

    static final double TICK = 0.02;

    private final FakeTimer clock = new FakeTimer();
    private final VolleySequence volley = new VolleySequence(SimElapsedTime.factory(clock));

    /** Advances seconds of loops with the shooters ready or not; returns the loops it requested the gates. */
    int run(double seconds, boolean ready) {
        int n = (int) Math.round(seconds / TICK);
        int requested = 0;
        for (int i = 0; i < n; i++) {
            clock.advance(TICK);
            volley.update(ready);
            if (volley.requestsGates()) requested++;
        }
        return requested;
    }

    @Test
    void shootersThatNeverGetToSpeedFireAnywayAtTheTimeout() {
        volley.press();
        assertEquals(0, run(VolleySequence.SPINUP_TIMEOUT_S - 0.1, false));
        assertTrue(volley.running(), "still waiting just before the timeout");
        int requested = run(VolleySequence.FIRE_WINDOW_S + 0.5, false);
        assertEquals(VolleySequence.FIRE_WINDOW_S, requested * TICK, 0.2 + 1.5 * TICK,
                "fires one window anyway once the spin-up time is up");
        assertFalse(volley.running());
    }

    @Test
    void atSpeedItRequestsTheGatesForOneWindowThenStops() {
        volley.press();
        run(0.3, false);
        int requested = run(3.0, true);
        assertEquals(VolleySequence.FIRE_WINDOW_S, requested * TICK, 1.5 * TICK, "one fire window");
        assertFalse(volley.running());
    }

    @Test
    void aSecondPressCancelsAndAThirdStartsAgain() {
        volley.press();
        run(0.1, true);
        assertTrue(volley.requestsGates());
        volley.press();
        assertFalse(volley.running(), "cancelled at once, mid-window");
        volley.press();
        assertEquals(VolleySequence.Phase.SPIN_UP, volley.phase(), "a fresh press starts over from spin-up");
    }

    /** The target boost: 0 while spinning up, climbing through the fire window, capped, 0 after. */
    @Test
    void theTargetClimbsThroughTheFireWindowSoTheLastPollenIsNotShort() {
        double saved = VolleySequence.BOOST_RPM_PER_SHOT;
        VolleySequence.BOOST_RPM_PER_SHOT = 68.0;   // teleop's is off; the steps still have to work
        try {
            volley.press();
            run(0.3, false);
            assertEquals(0.0, volley.boostRpm(), 1e-9, "no boost while spinning up");
            run(TICK, true);                                    // at speed: the window starts
            double first = volley.boostRpm();
            run(1.2, true);                                     // the 4th pollen: 1.2 s into the window
            double fourth = volley.boostRpm();
            assertTrue(first < 10.0, "the first pollen leaves at about the plain speed: +" + first);
            assertEquals(Math.min(VolleySequence.BOOST_MAX_RPM, 3 * VolleySequence.BOOST_RPM_PER_SHOT), fourth, 1e-9,
                    "the 4th gets three steps: +" + fourth);
            // Steps, not a ramp: the target changes once a pollen (a change resets the shooter's I and D).
            double before = volley.boostRpm();
            run(TICK, true);
            assertEquals(before, volley.boostRpm(), 1e-9, "no change loop to loop between pollen");
            assertTrue(fourth >= 100.0, "a real boost by the 4th: +" + fourth);
            run(3.0, true);
            assertFalse(volley.running());
            assertEquals(0.0, volley.boostRpm(), 1e-9, "no boost after the volley");
        } finally {
            VolleySequence.BOOST_RPM_PER_SHOT = saved;
        }
    }

    /** Teleop's pollen all leave at one speed; the autos keep their own steps. */
    @Test
    void teleopHasNoBoostAndTheAutosKeepTheirs() {
        assertEquals(0.0, VolleySequence.boostRpmAt(1.3), 1e-9);
        assertEquals(204.0, VolleySequence.boostRpmAt(1.3, V2Constants.AUTO_BOOST_RPM_PER_SHOT), 1e-9);
    }

    /** firedAtSpeed: true through the window of a volley that started at speed, false for one that
     *  fired on the spin-up timeout, false outside the window. */
    @Test
    void firedAtSpeedTellsAnAtSpeedVolleyFromATimedOutOne() {
        volley.press();
        assertFalse(volley.firedAtSpeed(), "not while spinning up");
        run(0.1, true);
        assertTrue(volley.firedAtSpeed(), "started at speed");
        run(0.5, false);
        assertTrue(volley.firedAtSpeed(), "still, while the shots pull the speed down");
        run(3.0, false);
        assertFalse(volley.firedAtSpeed(), "not after the window");
        volley.press();
        run(VolleySequence.SPINUP_TIMEOUT_S + 0.1, false);
        assertTrue(volley.requestsGates(), "fired on the timeout");
        assertFalse(volley.firedAtSpeed(), "a timed-out volley is not at speed");
    }

    /** A far shot: the feed waits while the wheel is down, and the window still gives a full feed. */
    @Test
    void aSlowWheelHoldsTheFeedAndTheWindowWaitsForIt() {
        volley.press();
        run(TICK, true);
        int fed = 0, held = 0;
        for (int i = 0; i < 500 && volley.requestsGates(); i++) {
            double t = i * TICK;
            if (volley.pace(t > 0.3 && t < 0.7)) held++;
            else fed++;
            clock.advance(TICK);
            volley.update(true);
        }
        assertEquals(0.4, held * TICK, 2.5 * TICK, "held while the wheel was down");
        assertEquals(VolleySequence.FIRE_WINDOW_S, fed * TICK, 2.5 * TICK, "and the whole window still fed");
    }

    /** A wheel that never comes back cannot stop the volley. */
    @Test
    void aWheelThatNeverRecoversIsFedAnyway() {
        volley.press();
        run(TICK, true);
        int held = 0, loops = 0;
        while (volley.requestsGates() && loops < 1000) {
            if (volley.pace(true)) held++;
            clock.advance(TICK);
            volley.update(true);
            loops++;
        }
        assertEquals(VolleySequence.MAX_HOLD_S, held * TICK, 2.5 * TICK, "one wait, then it feeds");
        assertFalse(volley.running(), "and it ends");
        volley.press();
        run(TICK, true);
        assertTrue(volley.pace(true), "the next volley can wait again");
    }
}
