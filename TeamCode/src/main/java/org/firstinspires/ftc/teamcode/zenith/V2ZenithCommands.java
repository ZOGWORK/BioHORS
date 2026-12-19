package org.firstinspires.ftc.teamcode.zenith;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.groups.Groups;

import org.firstinspires.ftc.teamcode.commands.AutoVolley;
import org.firstinspires.ftc.teamcode.commands.V2Commands;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.zenith.ivy.NamedCommands;

import java.util.HashSet;
import java.util.Set;
import java.util.function.BooleanSupplier;

/**
 * The verbs and end conditions a Zenith auto may use on the V2 robot, on Ivy. The names and
 * arguments are the same as "commands" and "conditions" in autos/robot-v2.json. Each one is a thin
 * wrapper around the shared V2 commands ({@link V2Commands}, {@link AutoVolley}), so a Zenith auto
 * drives the robot exactly as the hand-written V2 autos do, with every number where it already lives.
 *
 *   intakeOn      command    intake + transfer collecting          V2Commands.intakeCollect
 *   intakeOff     command    intake + transfer stopped             V2Commands.intakeStop
 *   spinUp        command    the shooter at AUTO_SHOOTER_RPM, ends at speed (or SPINUP_TIMEOUT_S)
 *   score         command    turret on the up cell + AutoVolley(count); the robot stands still
 *   flowerBarDown command    the flower bar down                   V2Commands.flowerBar
 *   flowerBarStow command    the flower bar stowed                 V2Commands.flowerBar
 *   holdingPiece  condition  pollen aboard (TransferBallSensor)
 *   hopperFull    condition  4 aboard (IntakeCurrentSensor)
 *   hopperEmpty   condition  known empty (TransferBallSensor reads empty; false until it knows)
 */
public final class V2ZenithCommands {

    private V2ZenithCommands() {
    }

    /** What {@code score} needs from the robot class: when to fire, where to aim, and what to tell it. */
    public interface Volleys {
        /** The volley's start condition (V2Commands.autoReadyToShoot on the current up cell). */
        BooleanSupplier ready();

        /** The turret angle at the up cell from where the robot is now, clamped to the auto range. */
        double turretDeg();

        /** A volley started: the lights follow it. */
        void started(AutoVolley volley);

        /** A volley of {@code pieces} went in (the up cell may change). */
        void fired(int pieces);
    }

    public static void register(BioHorsV2Robot robot, Volleys volleys) {
        NamedCommands.register(BioHorsCommands.INTAKE_ON, (args, ctx) -> V2Commands.intakeCollect(robot));
        NamedCommands.register(BioHorsCommands.INTAKE_OFF, (args, ctx) -> V2Commands.intakeStop(robot));
        NamedCommands.register(BioHorsCommands.SPIN_UP, (args, ctx) -> Groups.sequential(
                V2Commands.shooterOn(robot, V2Constants.AUTO_SHOOTER_RPM),
                V2Commands.waitShooterAtSpeed(robot, ScoreCommand.SPINUP_TIMEOUT_S)));
        NamedCommands.register(BioHorsCommands.SCORE, (args, ctx) -> {
            int count = NamedCommands.argInt(args, BioHorsCommands.SCORE, "count");
            AutoVolley volley = new AutoVolley(robot, volleys.ready(), count, () -> volleys.fired(count));
            // Zenith builds every step at INIT: the lights follow this volley from when it STARTS.
            return alongside(volley, V2Commands.turretAim(robot, volleys::turretDeg), () -> volleys.started(volley));
        });
        NamedCommands.register(BioHorsCommands.FLOWER_BAR_DOWN, (args, ctx) -> V2Commands.flowerBar(robot, true));
        NamedCommands.register(BioHorsCommands.FLOWER_BAR_STOW, (args, ctx) -> V2Commands.flowerBar(robot, false));

        NamedCommands.registerCondition(BioHorsCommands.HOLDING_PIECE, robot.pollenAboard::anyAboard);
        NamedCommands.registerCondition(BioHorsCommands.HOPPER_FULL, robot.intakeFull::isFull);
        // Known empty only: the sensor reads nothing (null) until the transfer has run, and the preloads are aboard.
        NamedCommands.registerCondition(BioHorsCommands.HOPPER_EMPTY, () -> Boolean.FALSE.equals(robot.pollenAboard.loaded()));
    }

    /**
     * {@code main} with {@code helper} running beside it, in that order, each loop: done the loop
     * {@code main} is done (Ivy's deadline group sees it only the next loop). {@code main} ends as it
     * ended, {@code helper} is interrupted. {@code onStart} runs first when it starts. Requires both
     * children's requirements.
     */
    static Command alongside(Command main, Command helper, Runnable onStart) {
        Set<Object> req = new HashSet<>(main.requirements());
        req.addAll(helper.requirements());
        return Command.build()
                .requiring(req)
                .setStart(() -> {
                    onStart.run();
                    main.start();
                    helper.start();
                })
                .setExecute(() -> {
                    if (!main.done()) main.execute();
                    if (!helper.done()) helper.execute();
                })
                .setDone(main::done)
                .setEnd(condition -> {
                    main.end(condition);
                    helper.end(EndCondition.INTERRUPTED);
                });
    }
}
