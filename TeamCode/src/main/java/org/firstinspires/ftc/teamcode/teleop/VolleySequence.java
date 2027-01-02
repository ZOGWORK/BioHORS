package org.firstinspires.ftc.teamcode.teleop;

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
 *   <li>FIRE: gates requested for FIRE_WINDOW_S, then back to IDLE.</li>
 * </ul>
 */
public class VolleySequence {

    public enum Phase { IDLE, SPIN_UP, FIRE }

    /** Longest wait for the shooters to reach speed before the volley fires anyway, seconds. SET BY HAND. */
    public static double SPINUP_TIMEOUT_S = 2.0;
    /** How long the gates are requested once the shooters are at speed, seconds. SET BY HAND (the
     *  team, 2026-12-12: "rapid fire 4"): 1.8 s, the auto's time for a volley of 4 (ScoreCommand:
     *  4 x FEED_S_PER_PIECE 0.4 + FEED_EXTRA_S 0.2, PLACEHOLDER cadence); was 1.0 (MAINHORS26's whole
     *  sequence was 1050 ms, from a flywheel that was already spinning). 2.6 SET BY HAND (2026-12-31): at 2.2 a
     *  last ball reached the wheel 0.15 s after the gate was told to shut, and missed. The autos have their own time (AutoVolley). */
    public static double FIRE_WINDOW_S = 2.6;

    /** This far into the window the first three pollen have left, seconds: from here the feed runs at
     *  LAST_BALL_FEED, as the last one has none behind it to push it up. On the robot (logs, 2026-12-31) three leave
     *  by about 1.0 s and the last dawdled to 1.5 to 2.1 s. SET BY HAND: NEEDS CHECKING on the robot. */
    public static double LAST_BALL_FROM_S = 1.1;
    /** The intake's and the transfer's power for that last pollen, [0, 1]. SET BY HAND: NEEDS CHECKING. */
    public static double LAST_BALL_FEED = 1.0;

    /** During the fire window the shooter's target steps up this many rpm for each pollen after the
     *  first, so the later pollen of a rapid-fire 4 leave as fast as the first: each shot takes
     *  speed out of the flywheel and it has not all come back by the 4th. SET BY HAND (the team,
     *  2026-12-12: "it'll do 3 of them, but the last ball needs a little bit more power", it hits
     *  the bottom of the rim). SET BY HAND (the team, 2026-12-13, tuned on the robot in Panels: "my new perfect"; 3115 rpm / 70 was too jittery, 3140 / 60 the previous best): +195 rpm by the 4th. Raised to 68 (the team, 2026-12-13, in Panels: "more compensation for the last few balls"): +204 by the 4th. 0 turns it off.
     *  OFF in teleop since 2026-12-31: with two motors the wheel is back at speed by the third pollen, and the
     *  logs show each later one leaving about 200 rpm faster than the first, which is this boost. The autos
     *  keep it (V2Constants.AUTO_BOOST_RPM_PER_SHOT). Steps, not a ramp: a target change resets the shooter's integral
     *  and derivative, so it changes once a pollen, not every loop. */
    public static double BOOST_RPM_PER_SHOT = 0.0;
    /** One pollen every this many seconds in the window: the auto's cadence (ScoreCommand
     *  FEED_S_PER_PIECE). SET BY HAND (the team, 2026-12-13, tuned on the robot in Panels: grouping "perfect" at these). */
    public static double BOOST_SHOT_SPACING_S = 0.4;
    /** The boost stops here, rpm. SET BY HAND (the team, 2026-12-13, in Panels: 220 with the 68 step, so
     *  the 4th pollen's +204 is not cut; it was 200). */
    public static double BOOST_MAX_RPM = 220.0;

    private final ElapsedTime timer;
    private Phase phase = Phase.IDLE;
    private boolean firedAtSpeed = false;

    /** A far shot's feed waits for the wheel ({@link #pace}): the longest one wait, and all of a volley's waits together,
     *  seconds, so a wheel that never gets back to speed cannot stop the volley. SET BY HAND: NEEDS CHECKING on the robot. */
    public static double MAX_HOLD_S = 0.6;
    public static double MAX_HELD_S = 2.0;
    private boolean holding = false;
    private double holdSinceS, heldS, lastS;

    public VolleySequence() {
        this(ElapsedTime::new);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public VolleySequence(Supplier<ElapsedTime> timers) {
        this.timer = timers.get();
    }

    /** A Y press: starts the volley when idle, cancels it when running. */
    public void press() {
        phase = phase == Phase.IDLE ? Phase.SPIN_UP : Phase.IDLE;
        timer.reset();
    }

    /**
     * Once per loop, after the shooter loops have run.
     *
     * @param shootersReady every healthy shooter is at its target, and at least one is healthy
     */
    public void update(boolean shootersReady) {
        if (phase != Phase.FIRE) {
            holding = false;
            heldS = 0;
        }
        if (phase == Phase.SPIN_UP) {
            if (shootersReady || timer.seconds() >= SPINUP_TIMEOUT_S) {
                firedAtSpeed = shootersReady;
                phase = Phase.FIRE;
                timer.reset();
            }
        } else if (phase == Phase.FIRE && feedSeconds() >= FIRE_WINDOW_S) {
            phase = Phase.IDLE;
        }
    }

    /**
     * Once per loop in the fire window of a far shot, before the feed is set: true holds the intake and transfer still,
     * with the gate open, while the wheel is still down from the last pollen. The window and the last pollen's extra
     * feed do not count that time. Never called, or always with false: the volley is as it always was.
     */
    public boolean pace(boolean wheelSlow) {
        double now = phase == Phase.FIRE ? timer.seconds() : 0;
        if (holding) heldS += Math.max(0, now - lastS);
        lastS = now;
        if (phase != Phase.FIRE || !wheelSlow) holdSinceS = now;
        holding = phase == Phase.FIRE && wheelSlow && now - holdSinceS < MAX_HOLD_S && heldS < MAX_HELD_S;
        return holding;
    }

    /** Seconds of this fire window that the feed has run. */
    private double feedSeconds() {
        return timer.seconds() - heldS;
    }

    public Phase phase() {
        return phase;
    }

    public boolean running() {
        return phase != Phase.IDLE;
    }

    /** The fire window is down to its last pollen: feed at LAST_BALL_FEED. */
    public boolean feedingLastBall() {
        return phase == Phase.FIRE && feedSeconds() >= LAST_BALL_FROM_S;
    }

    /** The shooters are on for the volley (on top of whatever else has them on). */
    public boolean wantsShooters() {
        return running();
    }

    /** In the fire window of a volley that started with the shooters at speed (not on the spin-up
     *  timeout): its shots pull the speed down and the boost steps the target up, and it is still
     *  the volley working, so the teleop keeps READY for it. */
    public boolean firedAtSpeed() {
        return phase == Phase.FIRE && firedAtSpeed;
    }

    /** Rpm to add to the shooter's target now: one step a pollen through the fire window, 0 otherwise. */
    public double boostRpm() {
        if (phase != Phase.FIRE) return 0.0;
        return boostRpmAt(feedSeconds());
    }

    /** The teleop's boost this many seconds into a fire window: one BOOST_RPM_PER_SHOT step a pollen after
     *  the first, up to BOOST_MAX_RPM. */
    public static double boostRpmAt(double fireSeconds) {
        return boostRpmAt(fireSeconds, BOOST_RPM_PER_SHOT);
    }

    /** The same with another step a pollen: the autos' volleys (V2Constants.AUTO_BOOST_RPM_PER_SHOT). */
    public static double boostRpmAt(double fireSeconds, double rpmPerShot) {
        if (!(BOOST_SHOT_SPACING_S > 0) || !(fireSeconds >= 0)) return 0.0;
        double shotsBefore = Math.floor(fireSeconds / BOOST_SHOT_SPACING_S + 1e-6);
        return Math.max(0.0, Math.min(BOOST_MAX_RPM, rpmPerShot * shotsBefore));
    }

    /** The volley's own gate request, ORed with the driver's B request. */
    public boolean requestsGates() {
        return phase == Phase.FIRE;
    }
}
