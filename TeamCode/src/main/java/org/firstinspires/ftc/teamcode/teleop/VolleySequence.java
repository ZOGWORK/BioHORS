package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.Supplier;

/**
 * The teleop's Y volley: MAINHORS26's "intake auto sequence (Y)" on this robot. One press spins
 * both shooters up, then asks for the gates for a timed fire window, then lets go. A press while
 * it runs cancels it.
 *
 * It asks for the gates open during the fire window; the teleop ORs that with B's toggle and opens
 * them with no pose or aim check, and runs the intake through the window. It does not aim: the
 * driver aims with left trigger as usual.
 *
 * MAINHORS26 kicked one ball per press with its claw. This robot has no claw: everything aboard
 * that the intake feeds while the gates are open goes, so a press is a timed window, not one ball.
 *
 * Phases:
 * <ul>
 *   <li>IDLE: nothing.</li>
 *   <li>SPIN_UP: shooters on, waiting for every healthy shooter to reach its target. Not ready
 *       within SPINUP_TIMEOUT_S: it fires anyway (an untuned shooter may never sit inside its
 *       tolerance, and a press that silently did nothing looked broken).</li>
 *   <li>FIRE: gates requested for FIRE_WINDOW_S, then back to IDLE. With speed-gated feeding
 *       (the three-argument update, GatedFeeder.TELEOP_ENABLED: V2 TeleOp) the gate is open
 *       instead until GatedFeeder has fed its pollen one at a time, each once the flywheel is back
 *       near its target; requestsFeed() says when the transfer may push.</li>
 * </ul>
 */
@Configurable
public class VolleySequence {

    public enum Phase { IDLE, SPIN_UP, FIRE }

    /** Longest wait for the shooters to reach speed before the volley fires anyway, seconds. SET BY HAND. */
    public static double SPINUP_TIMEOUT_S = 2.0;
    /** How long the gates are requested once the shooters are at speed, seconds. SET BY HAND (the
     *  team, 2026-12-12: "rapid fire 4"): 1.8 s, the auto's time for a volley of 4 (ScoreCommand:
     *  4 x FEED_S_PER_PIECE 0.4 + FEED_EXTRA_S 0.2, PLACEHOLDER cadence); was 1.0 (MAINHORS26's whole
     *  sequence was 1050 ms, from a flywheel that was already spinning). */
    public static double FIRE_WINDOW_S = 1.8;

    /** During the fire window the shooter's target steps up this many rpm for each pollen after the
     *  first, so the later pollen of a rapid-fire 4 leave as fast as the first: each shot takes
     *  speed out of the flywheel and it has not all come back by the 4th. SET BY HAND (the team,
     *  2026-12-12: "it'll do 3 of them, but the last ball needs a little bit more power", it hits
     *  the bottom of the rim). The size is PLACEHOLDER: +150 rpm by the 4th; tune it live in
     *  Panels. 0 turns it off. Steps, not a ramp: a target change resets the shooter's integral
     *  and derivative, so it changes once a pollen, not every loop. */
    public static double BOOST_RPM_PER_SHOT = 50.0;
    /** One pollen every this many seconds in the window: the auto's cadence (ScoreCommand
     *  FEED_S_PER_PIECE, PLACEHOLDER). */
    public static double BOOST_SHOT_SPACING_S = 0.4;
    /** The boost stops here, rpm. PLACEHOLDER. */
    public static double BOOST_MAX_RPM = 200.0;

    private final ElapsedTime timer;
    private final GatedFeeder feeder;
    private boolean gated = false;
    private Phase phase = Phase.IDLE;
    private boolean firedAtSpeed = false;

    public VolleySequence() {
        this(ElapsedTime::new);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public VolleySequence(Supplier<ElapsedTime> timers) {
        this.timer = timers.get();
        this.feeder = new GatedFeeder(timers);
    }

    /** A Y press: starts the volley when idle, cancels it when running. */
    public void press() {
        phase = phase == Phase.IDLE ? Phase.SPIN_UP : Phase.IDLE;
        timer.reset();
        feeder.cancel();
    }

    /**
     * Once per loop, after the shooter loops have run, with speed-gated feeding when
     * GatedFeeder.TELEOP_ENABLED (V2 TeleOp): the fire window lasts until the feeder is done.
     *
     * @param shootersReady the shooter is at its target
     * @param measuredRpm   the shooter's measured speed
     * @param targetRpm     its target (without boostRpm, which is 0 while gated)
     */
    public void update(boolean shootersReady, double measuredRpm, double targetRpm) {
        if (phase == Phase.SPIN_UP) {
            gated = GatedFeeder.TELEOP_ENABLED;
            update(shootersReady);
            if (phase == Phase.FIRE && gated) feeder.start(measuredRpm);
            return;
        }
        if (phase == Phase.FIRE && gated) {
            feeder.update(measuredRpm, targetRpm);
            if (feeder.done()) {
                phase = Phase.IDLE;
                feeder.cancel();
            }
            return;
        }
        update(shootersReady);
    }

    /**
     * Once per loop, after the shooter loops have run.
     *
     * @param shootersReady every healthy shooter is at its target, and at least one is healthy
     */
    public void update(boolean shootersReady) {
        if (phase == Phase.SPIN_UP) {
            if (shootersReady || timer.seconds() >= SPINUP_TIMEOUT_S) {
                firedAtSpeed = shootersReady;
                phase = Phase.FIRE;
                timer.reset();
            }
        } else if (phase == Phase.FIRE && timer.seconds() >= FIRE_WINDOW_S) {
            phase = Phase.IDLE;
        }
    }

    public Phase phase() {
        return phase;
    }

    public boolean running() {
        return phase != Phase.IDLE;
    }

    /** The shooters are on for the volley (on top of whatever else has them on). */
    public boolean wantsShooters() {
        return running();
    }

    /** The transfer (and intake) may push now: the whole fire window, or with gated feeding only
     *  its pushes. */
    public boolean requestsFeed() {
        return phase == Phase.FIRE && (!gated || feeder.feeding());
    }

    /** True while gated feeding is holding the transfer for the flywheel's speed. */
    public boolean waitingForSpeed() {
        return phase == Phase.FIRE && gated && feeder.waitingForSpeed();
    }

    /** The gated feeder (for its log: ball index, feed rpm, timeouts). */
    public GatedFeeder feeder() {
        return feeder;
    }

    /** True if the running (or last) volley feeds gated. */
    public boolean gated() {
        return gated;
    }

    /** In the fire window of a volley that started with the shooters at speed (not on the spin-up
     *  timeout): its shots pull the speed down and the boost steps the target up, and it is still
     *  the volley working, so the teleop keeps READY for it. */
    public boolean firedAtSpeed() {
        return phase == Phase.FIRE && firedAtSpeed;
    }

    /** Rpm to add to the shooter's target now: one step a pollen through the fire window, 0 otherwise. */
    public double boostRpm() {
        // Not with gated feeding: each pollen then waits for the plain target and leaves at it, so
        // a boost would only make the later ones faster than the first, and wait longer for it.
        if (phase != Phase.FIRE || gated || !(BOOST_SHOT_SPACING_S > 0)) return 0.0;
        double shotsBefore = Math.floor(timer.seconds() / BOOST_SHOT_SPACING_S + 1e-6);
        return Math.max(0.0, Math.min(BOOST_MAX_RPM, BOOST_RPM_PER_SHOT * shotsBefore));
    }

    /** The volley's own gate request, ORed with the driver's B request. */
    public boolean requestsGates() {
        return phase == Phase.FIRE;
    }
}
