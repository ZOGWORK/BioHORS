package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.Supplier;

/**
 * Speed-gated feeding for a volley: feed ONE pollen (a short timed push of the transfer), then hold
 * the transfer until the flywheel is back near its target, then the next. Every pollen then leaves
 * at about the same speed.
 *
 * Why (the robot's logs, 2026-12-12): a Y volley pushed all 4 pollen into the wheel in about 0.25 s;
 * the flywheel fell 300-450 rpm (3100 to about 2750) with the motor at full power throughout, so the
 * 1st left at about 3100 and the 4th at about 2750, on a lower arc. One pollen alone dips it about
 * 80-100 rpm and it comes back quickly.
 *
 * "One pollen went" is a timed push (FEED_PULSE_S), not a detected dip: the hub's velocity moves in
 * about 43 rpm steps over a 50 ms window, so a 80-100 rpm dip shows up 50+ ms late, and at full feed
 * the next pollen is only about 60 ms behind; stopping on the dip would let two through. The wait
 * that follows starts after MIN_WAIT_S, so the dip has shown before the speed is judged.
 *
 * Every setting is live in Panels. None is measured yet: the pulse comes from the logged cadence,
 * the rest from the sim.
 */
@Configurable
public final class GatedFeeder {

    /** On for V2 TeleOp's Y volley. SET BY HAND (the team, 2026-12-12: "build it"). */
    public static boolean TELEOP_ENABLED = true;
    /** On for the V2 auto's volleys. Off: the auto parks at about 28.0 s of 30 and each gated volley
     *  costs time (see the PR); SET BY HAND, the team to decide. */
    public static boolean AUTO_ENABLED = false;
    /** Pollen per volley. SET BY HAND (V2 holds 4). */
    public static int BALLS = 4;
    /** The gate's time to open, seconds: the first push waits for it, or it pushes against a shut
     *  gate and moves nothing. PLACEHOLDER (the sim's gate servo is open after about 0.2 s). */
    public static double GATE_OPEN_S = 0.25;
    /** One push of the transfer, seconds: about one pollen's spacing at full feed. APPROX from the
     *  robot's logs (2026-12-12: 4 pollen in about 0.25 s, so about 0.06 s apart). */
    public static double FEED_PULSE_S = 0.06;
    /** After a push, the speed is not judged before this, seconds, so the pollen's dip has reached
     *  the hub's velocity (its 50 ms window) first. PLACEHOLDER. */
    public static double MIN_WAIT_S = 0.08;
    /** Back near the target means within this, rpm. PLACEHOLDER: above the hub's 43 rpm step. */
    public static double TOLERANCE_RPM = 60.0;
    /** ... continuously for this long, seconds (more than one 50 ms hub window). PLACEHOLDER. */
    public static double SETTLE_S = 0.06;
    /** The longest wait for the speed before the next push goes anyway, seconds: a volley never
     *  hangs on a flywheel that cannot recover. PLACEHOLDER. */
    public static double MAX_WAIT_S = 0.5;
    /** After the last push the transfer runs this much longer, so the last pollen clears, seconds.
     *  PLACEHOLDER (as the auto's FEED_EXTRA_S). */
    public static double CLEAR_S = 0.2;

    public enum State { IDLE, OPENING, PUSH, WAIT, CLEAR, DONE }

    private final ElapsedTime timer;
    private final ElapsedTime inTolerance;
    private State state = State.IDLE;
    private int ballIndex = 0;
    private int timeouts = 0;
    private boolean settling = false;
    private double feedRpm = Double.NaN;

    public GatedFeeder() {
        this(ElapsedTime::new);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public GatedFeeder(Supplier<ElapsedTime> timers) {
        this.timer = timers.get();
        this.inTolerance = timers.get();
    }

    /** Starts a volley (the gate is opening): the first pollen is pushed once the gate is open. */
    public void start(double measuredRpm) {
        ballIndex = 0;
        timeouts = 0;
        feedRpm = Double.NaN;
        state = State.OPENING;
        timer.reset();
    }

    /** Stops at once (a cancel). */
    public void cancel() {
        state = State.IDLE;
    }

    /** Once per loop while a volley fires. */
    public void update(double measuredRpm, double targetRpm) {
        switch (state) {
            case OPENING:
                if (timer.seconds() >= GATE_OPEN_S) push(measuredRpm);
                break;
            case PUSH:
                if (timer.seconds() >= FEED_PULSE_S) {
                    ballIndex++;
                    timer.reset();
                    settling = false;
                    state = ballIndex >= BALLS ? State.CLEAR : State.WAIT;
                }
                break;
            case WAIT: {
                double waited = timer.seconds();
                boolean near = Math.abs(targetRpm - measuredRpm) <= TOLERANCE_RPM;
                if (waited >= MIN_WAIT_S && near) {
                    if (!settling) {
                        settling = true;
                        inTolerance.reset();
                    }
                } else {
                    settling = false;
                }
                if (settling && inTolerance.seconds() >= SETTLE_S) {
                    push(measuredRpm);
                } else if (waited >= MAX_WAIT_S) {
                    timeouts++;
                    push(measuredRpm);
                }
                break;
            }
            case CLEAR:
                if (timer.seconds() >= CLEAR_S) state = State.DONE;
                break;
            default:
                break;
        }
    }

    private void push(double measuredRpm) {
        feedRpm = measuredRpm;
        state = State.PUSH;
        timer.reset();
    }

    /** The transfer (and intake) should feed now. */
    public boolean feeding() {
        return state == State.PUSH || state == State.CLEAR;
    }

    /** Holding the transfer until the flywheel is back near its target. */
    public boolean waitingForSpeed() {
        return state == State.WAIT;
    }

    public boolean done() {
        return state == State.DONE;
    }

    public State state() {
        return state;
    }

    /** Pollen pushed so far in this volley (0 while the first is being pushed). */
    public int ballIndex() {
        return ballIndex;
    }

    /** The measured rpm when the latest push began: that pollen's launch speed, about. */
    public double feedRpm() {
        return feedRpm;
    }

    /** Pushes that went on MAX_WAIT_S, the speed not back. */
    public int timeouts() {
        return timeouts;
    }
}
