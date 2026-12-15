package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.BlockedBehavior;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aim.AimController;

import java.util.Collections;
import java.util.HashSet;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * One V2 auto drive leg on Pedro, as an Ivy command, with the autos' give-up rules: a leg timeout
 * and a stuck check (TwoTipV2Auto.failSafes / OneTipV2Auto.stuck / CornerParkV2Auto's timeout).
 *
 * <p>Use this instead of {@code PedroCommands.follow}: that one finishes on
 * {@code follower.atParametricEnd()} (the path's parameter reaching its end, before the robot has
 * settled) and requires nothing, while every V2 auto has always waited for
 * {@code !follower.isBusy()}. This finishes exactly when the hand-written autos moved on.
 *
 * <ul>
 *   <li><b>Starts</b>: builds the path from its supplier NOW (so a path "from where the robot is"
 *       starts from the pose at that moment) and calls {@code follower.follow(path)}. A leg can be
 *       started again: each start rebuilds the path and resets its timers.</li>
 *   <li><b>Finishes</b> (checked in this order, every loop): {@link Outcome#ARRIVED} when
 *       {@code !follower.isBusy()} or the optional {@link #arriveWhen} condition holds;
 *       {@link Outcome#TIMED_OUT} once the leg has run {@link #timeoutS} seconds;
 *       {@link Outcome#STUCK} when the robot has moved slower than the stuck speed (and turned
 *       slower than {@link #STUCK_TURN_DEG_PER_S}) for the stuck time while the follower is busy.
 *       Timeout and stuck are off unless set. On a give-up, {@link #holdOnGiveUp} holds the pose
 *       where the robot is (CornerParkV2Auto, and TwoTipV2Auto's collect legs).</li>
 *   <li><b>Interrupted</b>: leaves the follower alone (the command that interrupted it, normally
 *       another leg, takes the follower over) and reports {@link Outcome#INTERRUPTED}.</li>
 *   <li><b>Requires</b> the follower, so two legs never drive at once: a new leg interrupts the
 *       old one (Ivy's default OVERRIDE at equal priority).</li>
 * </ul>
 *
 * Read {@link #outcome()} for telemetry, the state key or a park reason. Inside an Ivy group the
 * group checks a child's done() BEFORE its execute(), so the stuck check (updated in execute) is seen
 * one loop later there than when the leg is scheduled on its own; arrival and the timeout are
 * checked live either way.
 */
public final class DriveLeg implements Command {

    public enum Outcome { NOT_STARTED, RUNNING, ARRIVED, TIMED_OUT, STUCK, INTERRUPTED }

    /** Turning faster than this, degrees/s, counts as moving for the stuck check. CARRIED OVER from
     *  TwoTipV2Auto / OneTipV2Auto's stuck checks (Math.toRadians(20.0) inline there, unlabelled:
     *  treat as PLACEHOLDER). */
    public static final double STUCK_TURN_DEG_PER_S = 20.0;

    private final Follower follower;
    private final Supplier<Path> path;
    private final Set<Object> requirements;
    private DoubleSupplier timeoutS = () -> 0.0;
    private DoubleSupplier stuckS = () -> 0.0;
    private DoubleSupplier stuckSpeedInPerS = () -> 0.0;
    private boolean stuckCheck;
    private boolean holdOnGiveUp;
    private BooleanSupplier arriveWhen = () -> false;

    private final ElapsedTime legTimer = new ElapsedTime();
    private final ElapsedTime stillTimer = new ElapsedTime();
    private final ElapsedTime moveCheckTimer = new ElapsedTime();
    private Pose lastMovePose;
    private boolean stuckNow;
    private Outcome outcome = Outcome.NOT_STARTED;

    private DriveLeg(Follower follower, Supplier<Path> path) {
        this.follower = follower;
        this.path = path;
        Set<Object> req = new HashSet<>();
        req.add(follower);
        this.requirements = Collections.unmodifiableSet(req);
    }

    /** A leg that follows the path the supplier builds when the leg starts. Requires the follower. */
    public static DriveLeg follow(Follower follower, Supplier<Path> path) {
        return new DriveLeg(follower, path);
    }

    /** A leg on a path built already (its start pose is fixed now, not when the leg starts). */
    public static DriveLeg follow(Follower follower, Path path) {
        return new DriveLeg(follower, () -> path);
    }

    /** Give the leg up after this many seconds (read every loop, so a Panels field works); 0 or
     *  less = never. */
    public DriveLeg timeoutS(DoubleSupplier seconds) {
        this.timeoutS = seconds;
        return this;
    }

    public DriveLeg timeoutS(double seconds) {
        return timeoutS(() -> seconds);
    }

    /** Give the leg up once the robot has moved slower than {@code speedInPerS} (and turned slower
     *  than STUCK_TURN_DEG_PER_S) for {@code seconds} while the follower is busy. Both read every
     *  loop (TwoTipV2Auto.STUCK_S, STUCK_SPEED_IN_PER_S). */
    public DriveLeg stuckAfter(DoubleSupplier seconds, DoubleSupplier speedInPerS) {
        this.stuckS = seconds;
        this.stuckSpeedInPerS = speedInPerS;
        this.stuckCheck = true;
        return this;
    }

    /** On a timeout or stuck give-up, hold the pose where the robot is now. */
    public DriveLeg holdOnGiveUp() {
        this.holdOnGiveUp = true;
        return this;
    }

    /** Also count the leg as arrived when this holds (e.g. TwoTipV2Auto's chained legs:
     *  {@code follower.pathIndex() >= 1}, or the garden sweep's progress test). */
    public DriveLeg arriveWhen(BooleanSupplier condition) {
        this.arriveWhen = condition;
        return this;
    }

    /** How the last run of this leg ended (RUNNING while it runs, NOT_STARTED before). */
    public Outcome outcome() {
        return outcome;
    }

    /** Seconds since this leg last started. */
    public double seconds() {
        return legTimer.seconds();
    }

    /**
     * This leg started again from where the robot is each time it gives up, until it arrives: the
     * "never given up" park (OneTipV2Auto's TO_PARK). {@code onRetry} sees each give-up (TIMED_OUT or
     * STUCK) before the leg restarts in the same loop. Finishes only on arrival. Requires the
     * follower. Do not schedule this leg on its own at the same time.
     */
    public Command retryUntilArrived(Consumer<Outcome> onRetry) {
        DriveLeg leg = this;
        boolean[] arrived = {false};
        return Command.build()
                .requiring(requirements)
                .setStart(() -> {
                    arrived[0] = false;
                    leg.start();
                })
                .setExecute(() -> {
                    leg.execute();
                    if (!leg.done()) return;
                    leg.end(EndCondition.NATURALLY);
                    if (leg.outcome == Outcome.ARRIVED) {
                        arrived[0] = true;
                    } else {
                        onRetry.accept(leg.outcome);
                        leg.start();
                    }
                })
                .setDone(() -> arrived[0])
                .setEnd(c -> {
                    if (c != EndCondition.NATURALLY && leg.outcome == Outcome.RUNNING) leg.end(c);
                });
    }

    // ------------------------------------------------------------------ Command

    @Override
    public void start() {
        outcome = Outcome.RUNNING;
        legTimer.reset();
        stillTimer.reset();
        moveCheckTimer.reset();
        lastMovePose = null;
        stuckNow = false;
        follower.follow(path.get());
    }

    @Override
    public void execute() {
        if (outcome != Outcome.RUNNING || !stuckCheck) return;
        // The autos' stuck check, unchanged: speed (in/s) and turn rate over the loop.
        Pose now = follower.pose();
        double dt = moveCheckTimer.seconds();
        moveCheckTimer.reset();
        boolean moving = lastMovePose == null || dt <= 0
                || Math.hypot(now.x() - lastMovePose.x(), now.y() - lastMovePose.y()) / dt >= stuckSpeedInPerS.getAsDouble()
                || Math.abs(AimController.wrap(now.heading() - lastMovePose.heading())) / dt
                        >= Math.toRadians(STUCK_TURN_DEG_PER_S);
        lastMovePose = now;
        if (moving || !follower.isBusy()) stillTimer.reset();
        stuckNow = stillTimer.seconds() >= stuckS.getAsDouble();
    }

    @Override
    public boolean done() {
        if (outcome != Outcome.RUNNING) return outcome != Outcome.NOT_STARTED;
        double timeout = timeoutS.getAsDouble();
        if (!follower.isBusy() || arriveWhen.getAsBoolean()) outcome = Outcome.ARRIVED;
        else if (timeout > 0 && legTimer.seconds() >= timeout) outcome = Outcome.TIMED_OUT;
        else if (stuckCheck && stuckNow) outcome = Outcome.STUCK;
        return outcome != Outcome.RUNNING;
    }

    @Override
    public void end(EndCondition condition) {
        // Ivy groups call end() on children that never started when the group is interrupted.
        if (outcome == Outcome.NOT_STARTED) return;
        if (condition != EndCondition.NATURALLY) {
            if (outcome == Outcome.RUNNING) outcome = Outcome.INTERRUPTED;
            return;
        }
        if (holdOnGiveUp && (outcome == Outcome.TIMED_OUT || outcome == Outcome.STUCK)) {
            follower.hold(follower.pose());
        }
    }

    @Override
    public Set<Object> requirements() {
        return requirements;
    }

    @Override
    public int priority() {
        return 0;
    }

    @Override
    public InterruptedBehavior interruptedBehavior() {
        return InterruptedBehavior.END;
    }

    @Override
    public ConflictBehavior conflictBehavior() {
        return ConflictBehavior.OVERRIDE;
    }

    @Override
    public BlockedBehavior blockedBehavior() {
        return BlockedBehavior.CANCEL;
    }
}
