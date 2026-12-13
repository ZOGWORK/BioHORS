package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.junit.jupiter.api.Test;

/** GatedFeeder's sequence on a simulated clock: open the gate, push, wait for speed, push, clear. */
class GatedFeederTest {

    static final double TICK = 0.02;
    private final FakeTimer clock = new FakeTimer();
    private final GatedFeeder feeder = new GatedFeeder(SimElapsedTime.factory(clock));

    /** Runs loops at a fixed measured speed against target 3150; returns the loops it fed. */
    int run(double seconds, double measuredRpm) {
        int fed = 0;
        for (int i = 0, n = (int) Math.round(seconds / TICK); i < n; i++) {
            clock.advance(TICK);
            feeder.update(measuredRpm, 3150.0);
            if (feeder.feeding()) fed++;
        }
        return fed;
    }

    @Test
    void itWaitsForTheGateThenPushesOneAtATimeAndWaitsForSpeedBetween() {
        feeder.start(3150.0);
        assertFalse(feeder.feeding(), "no push before the gate is open");
        run(GatedFeeder.GATE_OPEN_S - TICK, 3150.0);
        assertFalse(feeder.feeding(), "still opening");
        run(2 * TICK, 3150.0);
        assertTrue(feeder.feeding(), "the first push once the gate is open");
        run(GatedFeeder.FEED_PULSE_S + TICK, 2900.0);          // the pollen went; the speed dipped
        assertEquals(1, feeder.ballIndex());
        assertTrue(feeder.waitingForSpeed(), "holding for the speed");
        assertEquals(0, run(0.3, 2900.0), "no push while the speed is down (within MAX_WAIT_S)");
        assertTrue(feeder.waitingForSpeed());
        run(GatedFeeder.SETTLE_S + 2 * TICK, 3140.0);          // back near the target and settled
        assertTrue(feeder.feeding(), "the next push once the speed is back");
        assertEquals(0, feeder.timeouts());
        assertEquals(3140.0, feeder.feedRpm(), 1e-9, "the rpm as that pollen was pushed");
    }

    @Test
    void aSpeedThatNeverComesBackPushesAfterMaxWaitAndTheVolleyEnds() {
        feeder.start(3150.0);
        run(10.0, 2500.0);                                     // never back near the target
        assertTrue(feeder.done(), "the volley ended anyway");
        assertEquals(GatedFeeder.BALLS, feeder.ballIndex(), "every pollen pushed");
        assertEquals(GatedFeeder.BALLS - 1, feeder.timeouts(), "each wait ran out");
    }

    /** At speed the whole time: the next push comes only after MIN_WAIT_S and then SETTLE_S, not
     *  after SETTLE_S alone (without MIN_WAIT_S it would come SETTLE_S after the push). */
    @Test
    void aSpeedAlreadyBackStillWaitsMinWaitSoThePollensDipShowsFirst() {
        feeder.start(3150.0);
        run(GatedFeeder.GATE_OPEN_S + TICK, 3150.0);
        assertTrue(feeder.feeding(), "first push");
        int loops = 0;
        while (feeder.feeding()) {
            run(TICK, 3150.0);
            loops++;
        }
        assertTrue(feeder.waitingForSpeed());
        double waited = 0.0;
        while (feeder.waitingForSpeed() && waited < 1.0) {
            run(TICK, 3150.0);
            waited += TICK;
        }
        assertTrue(feeder.feeding(), "pushed again");
        assertTrue(waited >= GatedFeeder.MIN_WAIT_S + GatedFeeder.SETTLE_S - 1e-9,
                "waited MIN_WAIT_S then SETTLE_S at speed, not SETTLE_S alone: " + waited + " s");
    }

    @Test
    void cancelStopsAtOnce() {
        feeder.start(3150.0);
        run(GatedFeeder.GATE_OPEN_S + TICK, 3150.0);
        assertTrue(feeder.feeding());
        feeder.cancel();
        assertFalse(feeder.feeding());
        assertEquals(0, run(1.0, 3150.0), "nothing after a cancel");
    }
}
