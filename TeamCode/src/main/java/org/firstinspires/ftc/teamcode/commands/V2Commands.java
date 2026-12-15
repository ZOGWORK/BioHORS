package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.PoseHandoff;
import org.firstinspires.ftc.teamcode.auto.TwoTipV2Auto;
import org.firstinspires.ftc.teamcode.auto.V2ShootingZone;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.teleop.VolleySequence;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Ivy command factories for the V2 robot ({@link BioHorsV2Robot}), shared by the V2 autos and teleop.
 * See commands/README.md for the loop every OpMode follows.
 *
 * Requirements are the subsystem objects themselves ({@code robot.shooter}, {@code robot.turret},
 * {@code robot.gate}, {@code robot.intake} + {@code robot.transfer}, {@code robot.flowerBar},
 * {@code robot.lights}; the follower for driving), so a new command on a subsystem interrupts the
 * one holding it (Ivy's default: equal priority overrides).
 *
 * The subsystems latch what they are told (a motor keeps its power, a servo its position, the
 * shooter its target), so most factories are instant: they set, and finish the same loop. Commands
 * that must follow something every loop (an aim, a changing rpm, the lights) run until interrupted.
 * Nothing here stops a motor when it ends unless it says so: every OpMode calls
 * {@code robot.stop()} when it stops.
 *
 * No numbers live here: every power, speed and time is read from V2Constants, IntakeController,
 * TwoTipV2Auto, VolleySequence or ScoreCommand, where they keep their provenance labels.
 */
public final class V2Commands {

    private V2Commands() {
    }

    // ------------------------------------------------------------------ shooter

    /** Shooter on at {@code rpm} (read once, at start). Instant. Requires the shooter. */
    public static CommandBuilder shooterOn(BioHorsV2Robot robot, double rpm) {
        return Commands.instant(() -> {
            robot.shooter.setTargetRpm(rpm);
            robot.shooter.setShooterOn(true);
        }).requiring(robot.shooter);
    }

    /** Shooter on, its target following {@code rpm} every loop (a trim, a boost, a distance table).
     *  Runs until interrupted; leaves the shooter on at its last target when it ends. Requires the
     *  shooter. */
    public static CommandBuilder shooterTrack(BioHorsV2Robot robot, DoubleSupplier rpm) {
        return Command.build()
                .setStart(() -> {
                    robot.shooter.setTargetRpm(rpm.getAsDouble());
                    robot.shooter.setShooterOn(true);
                })
                .setExecute(() -> robot.shooter.setTargetRpm(rpm.getAsDouble()))
                .setDone(() -> false)
                .requiring(robot.shooter);
    }

    /** Shooter off (the target is kept). Instant. Requires the shooter. */
    public static CommandBuilder shooterOff(BioHorsV2Robot robot) {
        return Commands.instant(() -> robot.shooter.setShooterOn(false)).requiring(robot.shooter);
    }

    /** Waits until the shooter is at its target ({@code isAtTarget}, updated by the robot's own
     *  update) or {@code timeoutS} has passed (0 or less: no timeout). Requires nothing: it only reads. */
    public static CommandBuilder waitShooterAtSpeed(BioHorsV2Robot robot, double timeoutS) {
        ElapsedTime t = new ElapsedTime();
        return Command.build()
                .setStart(t::reset)
                .setDone(() -> robot.shooter.isAtTarget() || (timeoutS > 0 && t.seconds() >= timeoutS));
    }

    // ------------------------------------------------------------------ turret

    /** The turret at {@code deg} (turret degrees, + = left / CCW, soft limits applied by the
     *  turret), set at start and every loop. Runs until interrupted. Requires the turret.
     *  The robot's own update ({@code robot.turret.update()}, in updateMechanisms) still runs in
     *  the OpMode loop. */
    public static CommandBuilder turretAim(BioHorsV2Robot robot, DoubleSupplier deg) {
        return Command.build()
                .setStart(() -> robot.turret.setAngleDeg(deg.getAsDouble()))
                .setExecute(() -> robot.turret.setAngleDeg(deg.getAsDouble()))
                .setDone(() -> false)
                .requiring(robot.turret);
    }

    /** The turret held forward (0 deg). Runs until interrupted. Requires the turret. */
    public static CommandBuilder turretForward(BioHorsV2Robot robot) {
        return turretAim(robot, () -> 0.0);
    }

    /** Waits until the turret's estimate is on its command, or {@code timeoutS} (0 or less: none).
     *  Requires nothing. */
    public static CommandBuilder waitTurretOnTarget(BioHorsV2Robot robot, double timeoutS) {
        ElapsedTime t = new ElapsedTime();
        return Command.build()
                .setStart(t::reset)
                .setDone(() -> robot.turret.isOnTarget() || (timeoutS > 0 && t.seconds() >= timeoutS));
    }

    /** The turret angle, degrees, that points at our cell's aim point from a pose (the autos'
     *  liveTurretDeg). Not clamped: see {@link #clampAutoTurret}. */
    public static double turretDegToCell(Alliance alliance, FieldTargets.Cell cell, Pose pose) {
        double[] aim = FieldTargets.cellAimPoint(alliance, cell);
        return TurretController.angleToTargetDeg(pose.x(), pose.y(), pose.heading(), aim[0], aim[1]);
    }

    /** Clamped to the autos' turret range, {@link TwoTipV2Auto#AUTO_TURRET_MAX_DEG} either way. */
    public static double clampAutoTurret(double deg) {
        return Math.max(-TwoTipV2Auto.AUTO_TURRET_MAX_DEG, Math.min(TwoTipV2Auto.AUTO_TURRET_MAX_DEG, deg));
    }

    /**
     * The autos' volley start condition (TwoTipV2Auto.readyToShoot / OneTipV2Auto's): the follower
     * is not driving, the robot stands in a legal shooting zone for the cell, the cell is within
     * the auto turret range, and the shooter and turret are on target. Read live each call.
     */
    public static BooleanSupplier autoReadyToShoot(BioHorsV2Robot robot, Follower follower, Alliance alliance,
                                                   Supplier<FieldTargets.Cell> cell) {
        return () -> {
            Pose pose = follower.pose();
            FieldTargets.Cell c = cell.get();
            return !follower.isBusy() && V2ShootingZone.inZone(alliance, c, pose)
                    && Math.abs(turretDegToCell(alliance, c, pose)) <= TwoTipV2Auto.AUTO_TURRET_MAX_DEG
                    && robot.shooter.isAtTarget() && robot.turret.isOnTarget();
        };
    }

    // ------------------------------------------------------------------ gate

    /** Gate open. Instant. Requires the gate. */
    public static CommandBuilder gateOpen(BioHorsV2Robot robot) {
        return Commands.instant(() -> robot.gate.setClosed(false)).requiring(robot.gate);
    }

    /** Gate shut. Instant. Requires the gate. */
    public static CommandBuilder gateClose(BioHorsV2Robot robot) {
        return Commands.instant(() -> robot.gate.setClosed(true)).requiring(robot.gate);
    }

    // ------------------------------------------------------------------ intake + transfer

    /** Collecting: intake in at {@link IntakeController#INTAKE_POWER}, transfer at
     *  {@link V2Constants#TRANSFER_INTAKE_POWER} (pollen stack against a shut gate). Instant; the
     *  motors keep running. Requires the intake and transfer. */
    public static CommandBuilder intakeCollect(BioHorsV2Robot robot) {
        return Commands.instant(() -> {
            robot.intake.setPower(IntakeController.INTAKE_POWER);
            robot.transfer.setPower(V2Constants.TRANSFER_INTAKE_POWER);
        }).requiring(robot.intake, robot.transfer);
    }

    /** Feeding the shooter: intake at {@link V2Constants#INTAKE_FEED_POWER}, transfer at
     *  {@link V2Constants#TRANSFER_FEED_POWER}. Instant; the motors keep running (open the gate
     *  yourself, or use {@link AutoVolley}). Requires the intake and transfer. */
    public static CommandBuilder intakeFeed(BioHorsV2Robot robot) {
        return Commands.instant(() -> {
            robot.intake.setPower(V2Constants.INTAKE_FEED_POWER);
            robot.transfer.feed();
        }).requiring(robot.intake, robot.transfer);
    }

    /** Intake and transfer stopped. Instant. Requires the intake and transfer. */
    public static CommandBuilder intakeStop(BioHorsV2Robot robot) {
        return Commands.instant(() -> {
            robot.intake.stop();
            robot.transfer.stop();
        }).requiring(robot.intake, robot.transfer);
    }

    // ------------------------------------------------------------------ flower bar

    /** Flower bar down (collect) or stowed. Instant. Requires the flower bar; with no flower bar in
     *  the config ({@code robot.flowerBar == null}) it does nothing and requires nothing. The OpMode
     *  loop still calls {@code robot.flowerBar.update()} so a Panels edit moves the bar. */
    public static CommandBuilder flowerBar(BioHorsV2Robot robot, boolean down) {
        if (robot.flowerBar == null) return Commands.instant(() -> { });
        return Commands.instant(() -> robot.flowerBar.setDown(down)).requiring(robot.flowerBar);
    }

    // ------------------------------------------------------------------ lights

    /**
     * The indicator lights every loop: {@code setFault(fault)} then {@code update(ready)} (green only
     * when ready to shoot; red on a fault). Runs until interrupted. Requires the lights.
     *
     * It runs inside Scheduler.execute(), BEFORE the robot's own update in the loop, so a
     * {@code ready} that reads the shooter or turret (updated there) sees last loop's values. The
     * autos computed their green after the update: where that loop matters, call
     * {@code robot.lights.update(...)} in the loop after the update instead of using this.
     */
    public static CommandBuilder lights(BioHorsV2Robot robot, BooleanSupplier fault, BooleanSupplier ready) {
        return Command.build()
                .setExecute(() -> {
                    robot.lights.setFault(fault.getAsBoolean());
                    robot.lights.update(ready.getAsBoolean());
                })
                .setDone(() -> false)
                .requiring(robot.lights);
    }

    // ------------------------------------------------------------------ teleop volley

    /**
     * Teleop's Y volley ({@link VolleySequence}) as a command, the sequence object unchanged: start
     * presses it (IDLE -> SPIN_UP), each loop updates it with {@code shooterReady}, it finishes when
     * the sequence is back to IDLE (after the fire window), and an interrupt or cancel presses it
     * again (cancels the volley). The teleop loop still reads the sequence for the gate, feed and
     * boost ({@code requestsGates()}, {@code boostRpm()}, {@code firedAtSpeed()}), so this requires
     * nothing. VolleySequence.update ran AFTER the robot's update in V2TeleOp; inside
     * Scheduler.execute it sees last loop's shooter state.
     */
    public static CommandBuilder teleopVolley(VolleySequence sequence, BooleanSupplier shooterReady) {
        return Command.build()
                .setStart(() -> {
                    if (!sequence.running()) sequence.press();
                })
                .setExecute(() -> sequence.update(shooterReady.getAsBoolean()))
                .setDone(() -> !sequence.running())
                .setEnd(c -> {
                    if (c != EndCondition.NATURALLY && sequence.running()) sequence.press();
                });
    }

    // ------------------------------------------------------------------ the match

    /** Seconds until the autos' park reserve starts (negative once it has): TwoTipV2Auto.AUTO_S
     *  minus PARK_RESERVE_S minus the match time. */
    public static double secondsUntilParkReserve(double matchSeconds) {
        return TwoTipV2Auto.AUTO_S - TwoTipV2Auto.PARK_RESERVE_S - matchSeconds;
    }

    /** Hands the follower's pose to the TeleOp (PoseHandoff), if it is a finite pose. Call it in the
     *  OpMode's finally, as the autos do. */
    public static void handOffPose(Alliance alliance, Follower follower) {
        if (follower == null) return;
        Pose pose = follower.pose();
        if (pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y())) {
            PoseHandoff.save(alliance, pose.x(), pose.y(), pose.heading());
        }
    }
}
