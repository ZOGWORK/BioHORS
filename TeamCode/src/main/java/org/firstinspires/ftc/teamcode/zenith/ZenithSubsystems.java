package org.firstinspires.ftc.teamcode.zenith;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.BioHorsRobot;

/**
 * The SolversLib subsystems the Zenith auto's commands require. Each wraps one part of
 * {@link BioHorsRobot}; the names match the "requires" lists in autos/robot.json
 * (drive, intake, launcher).
 */
public final class ZenithSubsystems {

    private ZenithSubsystems() {
    }

    /** The drive, as the Pedro follower drives it. Every Zenith path step requires it. */
    public static class Drive extends SubsystemBase {
        private final Follower follower;
        private final ForesightConfig config;

        public Drive(Follower follower, ForesightConfig config) {
            this.follower = follower;
            this.config = config;
        }

        public Follower follower() {
            return follower;
        }

        private org.firstinspires.ftc.teamcode.auto.PinpointWatchdog watchdog;
        private Runnable stopMotors;
        private boolean halted;

        /**
         * Halts the drive for the rest of the auto once the watchdog trips (odometry lost): the
         * follower stops and is no longer updated, and the drive motors are held at zero.
         */
        public void watch(org.firstinspires.ftc.teamcode.auto.PinpointWatchdog watchdog, Runnable stopMotors) {
            this.watchdog = watchdog;
            this.stopMotors = stopMotors;
        }

        /** True once the watchdog has halted the drive. */
        public boolean halted() {
            return halted;
        }

        /** The follower updates once per loop, here: the SolversLib scheduler calls periodic every loop. */
        @Override
        public void periodic() {
            if (watchdog != null && watchdog.update()) {
                if (!halted) {
                    halted = true;
                    follower.stop();
                }
                stopMotors.run();
                return;
            }
            follower.update();
        }

        /** Caps a path at a fraction of the robot's top forward speed while it is followed.
         * maxVelocityConstraint is the cap in in/s; Pedro 3.0.2's maxPathSpeed is a multiplier on the
         * achievable speed, so passing in/s to it never slowed anything (sweeps ran at 52 in/s at 0.2). */
        public Path atSpeed(Path path, double speedFraction) {
            double f = Math.max(0.05, Math.min(1.0, speedFraction));
            return path.with(config.maxVelocityConstraint.at(f * Constants.MAX_FORWARD_IN_PER_S));
        }
    }

    /** Both intake motors, plus the pollen estimate's intake side (collection only, not feeding). */
    public static class Intake extends SubsystemBase {
        private final BioHorsRobot robot;
        private final PollenEstimate pollen;
        private final ElapsedTime loop = new ElapsedTime();
        private boolean runningIn = false;
        private boolean wantedOn = false;   // intakeOn ran and no intakeOff since
        private java.util.function.BooleanSupplier halted = () -> false;

        public Intake(BioHorsRobot robot, PollenEstimate pollen) {
            this.robot = robot;
            this.pollen = pollen;
        }

        /** Once this is true (the auto halted) no command can turn the intake on. */
        public void haltWhen(java.util.function.BooleanSupplier halted) {
            this.halted = halted;
        }

        public void in() {
            if (halted.getAsBoolean()) {
                stop();
                return;
            }
            runningIn = true;
            wantedOn = true;
            robot.intake.setPower(org.firstinspires.ftc.teamcode.subsystems.MechanismConstants.AUTO_INTAKE_POWER);
        }

        /**
         * Runs the intake inward to push pollen through the open gate into the shooter. This is
         * not collecting, so it does not add to the pollen estimate (ScoreCommand takes the
         * launched pollen away when the volley ends).
         */
        public void feed() {
            runningIn = false;
            if (halted.getAsBoolean()) {
                robot.intake.stop();
                return;
            }
            robot.intake.setPower(org.firstinspires.ftc.teamcode.subsystems.MechanismConstants.AUTO_FEED_POWER);
        }

        /**
         * After a volley (or while paused off the spot): if the intake was on it keeps running in, but
         * not as collecting, so the drive to the next pickup does not fill the pollen estimate; the
         * next intakeOn (at the pickup) counts again. Else off.
         */
        public void afterFeed() {
            if (wantedOn && !halted.getAsBoolean()) {
                runningIn = false;
                robot.intake.setPower(org.firstinspires.ftc.teamcode.subsystems.MechanismConstants.AUTO_INTAKE_POWER);
            } else {
                runningIn = false;
                robot.intake.stop();
            }
        }

        public void stop() {
            runningIn = false;
            wantedOn = false;
            robot.intake.stop();
        }

        @Override
        public void periodic() {
            double dt = loop.seconds();
            loop.reset();
            if (!runningIn) return;
            if (org.firstinspires.ftc.teamcode.subsystems.MechanismConstants.INTAKE_SENSOR_ENABLED) {
                if (robot.intakeLoad.hasReading()) pollen.sensed(robot.intakeLoad.count());
            } else if (dt < 0.25) {
                pollen.intakeRan(dt);
            }
        }
    }

    /** The flower bar (flowerLeft + flowerRight): stowed, or down to collect from a flower. */
    public static class FlowerBar extends SubsystemBase {
        private final BioHorsRobot robot;

        public FlowerBar(BioHorsRobot robot) {
            this.robot = robot;
            robot.flowerBar.setDown(false);
        }

        public void down() {
            robot.flowerBar.setDown(true);
        }

        public void stow() {
            robot.flowerBar.setDown(false);
        }
    }

    /** The pollen shooter and the pollen gate (gateRight). Auto is pollen only. */
    public static class Launcher extends SubsystemBase {
        private final BioHorsRobot robot;

        private java.util.function.BooleanSupplier halted = () -> false;

        public Launcher(BioHorsRobot robot) {
            this.robot = robot;
            robot.pollenGate.setClosed(true);
        }

        /**
         * Once this is true (the auto halted) the shooters, the intake and the gates are held off
         * every loop, and no command can turn them on again.
         */
        public void haltWhen(java.util.function.BooleanSupplier halted) {
            this.halted = halted;
        }

        public void spinUp() {
            if (halted.getAsBoolean()) return;
            // Auto fires at the SAME speed as TeleOp: POLLEN_SHOOTER.targetRpm is the one place
            // that speed lives (3050 rpm today; auto had its own 3100 until 2026-12-12).
            robot.pollenShooter.setTargetRpm(org.firstinspires.ftc.teamcode.subsystems.MechanismConstants.POLLEN_SHOOTER.targetRpm);
            robot.pollenShooter.setShooterOn(true);
        }

        public void stop() {
            robot.pollenShooter.setShooterOn(false);
        }

        public boolean atSpeed() {
            return robot.pollenShooter.isShooterOn() && robot.pollenShooter.isAtTarget();
        }

        /** Fast enough to fire after a spin-up timeout (MechanismConstants.SPINUP_MIN_FRACTION). */
        public boolean nearSpeed() {
            return robot.pollenShooter.atLeastFractionOfTarget(
                    org.firstinspires.ftc.teamcode.subsystems.MechanismConstants.SPINUP_MIN_FRACTION);
        }

        private int spinUpFailures;

        /** A volley gave up: the flywheel never got near its speed. */
        public void spinUpFailed() {
            spinUpFailures++;
        }

        /** Volleys skipped this run because the flywheel never got near its speed. */
        public int spinUpFailures() {
            return spinUpFailures;
        }

        public void openGate() {
            if (halted.getAsBoolean()) return;
            robot.pollenGate.setClosed(false);
        }

        public void closeGate() {
            robot.pollenGate.setClosed(true);
        }

        /** The volley emptied the robot: the intake sensor's count starts again from nothing. */
        public void emptied() {
            robot.intakeLoad.emptied();
        }

        /** Lifts the flower bar slightly while a volley runs, so the shots clear it. */
        public void barClearOfShots(boolean shooting) {
            robot.flowerBar.setShooting(shooting);
        }

        /** Both shooters' velocity loops run every loop (the nectar one stays off in auto). */
        @Override
        public void periodic() {
            if (halted.getAsBoolean()) {
                robot.pollenShooter.setShooterOn(false);
                robot.nectarShooter.setShooterOn(false);
                robot.pollenGate.setClosed(true);
                robot.nectarGate.setClosed(true);
                robot.intake.stop();
            }
            robot.updateMechanisms();   // with the shooters off this writes zero power
        }
    }
}
