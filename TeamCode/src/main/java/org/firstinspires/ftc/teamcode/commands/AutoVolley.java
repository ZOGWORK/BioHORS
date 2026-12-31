package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.BlockedBehavior;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.TwoTipV2Auto;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.teleop.VolleySequence;
import org.firstinspires.ftc.teamcode.zenith.ScoreCommand;

import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.Set;
import java.util.function.BooleanSupplier;

/**
 * One V2 auto volley as an Ivy command: TwoTipV2Auto.volley / OneTipV2Auto.volley and the shooting
 * states' part of their mechanisms(), unchanged. Every number is read live from where it lives
 * (Panels edits apply within a loop, as before).
 *
 * <ul>
 *   <li><b>Starts</b>: waiting, gate shut.</li>
 *   <li><b>Each loop, waiting</b>: the intake runs in ({@link IntakeController#INTAKE_POWER}) and the
 *       transfer at {@link V2Constants#TRANSFER_INTAKE_POWER}, so the pollen stack against the shut
 *       gate. Once {@code ready} holds it starts firing; if it has not held for
 *       {@link TwoTipV2Auto#VOLLEY_WAIT_S} + {@link ScoreCommand#SPINUP_TIMEOUT_S} the volley is
 *       SKIPPED (finishes with {@link #skipped()} true, nothing fed).</li>
 *   <li><b>Each loop, firing</b>: gate open, intake and transfer at
 *       {@link V2Constants#AUTO_FEED_POWER}, the shooter's target {@link V2Constants#AUTO_SHOOTER_RPM} plus teleop's volley boost
 *       ({@link VolleySequence#boostRpmAt}) when {@link V2Constants#AUTO_VOLLEY_BOOST} is on, for
 *       {@code pieces} x {@link ScoreCommand#FEED_S_PER_PIECE} + {@link ScoreCommand#FEED_EXTRA_S}.
 *       Then the gate shuts, the target goes back to AUTO_SHOOTER_RPM, the intake-current sensor is
 *       told the hopper emptied, {@code onFired} runs, and it finishes with {@link #fired()} true.</li>
 *   <li><b>Interrupted</b> (e.g. the park deadline): stops firing, shuts the gate and puts the target
 *       back to AUTO_SHOOTER_RPM. The intake and transfer are left as they are for the next command.</li>
 *   <li><b>Requires</b> the shooter, gate, intake and transfer (not the turret: aim with
 *       {@link V2Commands#turretAim} alongside it). It does not turn the shooter on: do that at PLAY
 *       ({@link V2Commands#shooterOn}).</li>
 * </ul>
 *
 * For the lights, call {@link #lightReady()} after the robot's own update, where the autos computed
 * it: true while firing, or while waiting and {@code ready} holds.
 */
public final class AutoVolley implements Command {

    private final BioHorsV2Robot robot;
    private final BooleanSupplier ready;
    private final int pieces;
    private final Runnable onFired;
    private final Set<Object> requirements;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean active;
    private boolean firing;
    private boolean finished;
    private boolean fired;
    private boolean skipped;

    /**
     * @param ready   the volley's start condition, read every loop while waiting (the autos':
     *                {@link V2Commands#autoReadyToShoot})
     * @param pieces  pollen fed, for the fire window's length (TwoTipV2Auto.VOLLEY / PRELOAD, 4)
     * @param onFired runs once when the fire window ends (not on a skip or an interrupt); may be null
     */
    public AutoVolley(BioHorsV2Robot robot, BooleanSupplier ready, int pieces, Runnable onFired) {
        this.robot = robot;
        this.ready = ready;
        this.pieces = pieces;
        this.onFired = onFired;
        this.requirements = Collections.unmodifiableSet(new HashSet<>(Arrays.asList(
                robot.shooter, robot.gate, robot.intake, robot.transfer)));
    }

    /** Waiting for ready, or firing. */
    public boolean active() {
        return active;
    }

    /** The gate is open and the intake and transfer feed. */
    public boolean firing() {
        return firing;
    }

    /** The last run fed its pollen. */
    public boolean fired() {
        return fired;
    }

    /** The last run gave up waiting (never ready) and fed nothing. */
    public boolean skipped() {
        return skipped;
    }

    /** Green on the lights: firing, or waiting with the start condition holding. */
    public boolean lightReady() {
        return firing || (active && !finished && ready.getAsBoolean());
    }

    /** Seconds since the volley started waiting, or since it started firing. */
    public double seconds() {
        return timer.seconds();
    }

    // ------------------------------------------------------------------ Command

    @Override
    public void start() {
        active = true;
        firing = false;
        finished = false;
        fired = false;
        skipped = false;
        timer.reset();
    }

    @Override
    public void execute() {
        if (finished) return;
        // The volley's state, as TwoTipV2Auto.volley.
        if (!firing) {
            if (ready.getAsBoolean()) {
                firing = true;
                timer.reset();
            } else if (timer.seconds() >= TwoTipV2Auto.VOLLEY_WAIT_S + ScoreCommand.SPINUP_TIMEOUT_S) {
                skipped = true;
                finished = true;
            }
        } else if (timer.seconds() >= pieces * ScoreCommand.FEED_S_PER_PIECE + ScoreCommand.FEED_EXTRA_S) {
            firing = false;
            finished = true;
            fired = true;
            robot.intakeFull.emptied();
            if (onFired != null) onFired.run();
        }
        // The outputs, as the autos' mechanisms() in a shooting state.
        robot.shooter.setTargetRpm(V2Constants.AUTO_SHOOTER_RPM
                + (firing && V2Constants.AUTO_VOLLEY_BOOST ? VolleySequence.boostRpmAt(timer.seconds(), V2Constants.AUTO_BOOST_RPM_PER_SHOT) : 0.0));
        if (firing) {
            robot.intake.setPower(V2Constants.AUTO_FEED_POWER);
            robot.transfer.setPower(V2Constants.AUTO_FEED_POWER);
        } else {
            robot.intake.setPower(IntakeController.INTAKE_POWER);
            robot.transfer.setPower(V2Constants.TRANSFER_INTAKE_POWER);
        }
        robot.gate.setClosed(!firing);
    }

    @Override
    public boolean done() {
        return finished;
    }

    @Override
    public void end(EndCondition condition) {
        if (!active) return;   // Ivy groups end() children that never started
        active = false;
        if (condition != EndCondition.NATURALLY) {
            firing = false;
            robot.gate.setClosed(true);
            robot.shooter.setTargetRpm(V2Constants.AUTO_SHOOTER_RPM);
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
