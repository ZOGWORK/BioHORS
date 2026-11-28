package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;

import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.PoseHandoff;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.IntakeCurrentSensor;
import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * V2 teleop: one pollen shooter on a turret. The turret aims, so the chassis does not have to.
 *
 * Controls (gamepad1):
 *   Left stick ............ drive (forward / strafe); right stick X turns
 *   Left trigger (hold) ... AIM: the turret tracks our hive's cell on this half of the field and
 *                           the shooter spins up. Released: the turret returns to forward.
 *   Right bumper (hold) ... FIRE: open the gate and run the transfer into the shooter. The driver decides; the
 *                           telemetry says READY when the shooter is at speed and the turret on target.
 *   Right trigger ......... intake in (the transfer runs at TRANSFER_INTAKE_POWER meanwhile)
 *   A (hold) .............. outtake: intake and transfer both run out
 *   Dpad down ............. shooter on / off without aiming
 *   X (hold) .............. RESET in the same corner as V1 (MainHorsTeleOp's RESET spot, held
 *                           RESET_HOLD_S): the pose snaps to it, the turret centres, and both lights
 *                           blink BLUE three times, then go back to purple / green.
 *   Dpad left / right ..... shooter target rpm - / +
 * Before PLAY: dpad left = RED, dpad right = BLUE (an auto's choice and pose are picked up).
 *
 * Both indicator lights are PURPLE, and GREEN with four pollen aboard. That and the rumble come from the intake current (IntakeCurrentSensor): calibrate
 * INTAKE_EMPTY_AMPS / INTAKE_FULL_AMPS from the "Intake amps" line first.
 */
@Configurable
@TeleOp(name = "V2 TeleOp", group = "V2")
public class V2TeleOp extends LinearOpMode {

    private static final double TRIGGER = 0.3;

    @Override
    public void runOpMode() {
        BioHorsV2Robot robot = new BioHorsV2Robot(hardwareMap, telemetry);
        Localizer localizer = Constants.createLocalizer(hardwareMap);

        Alliance alliance = PoseHandoff.savedAlliance() != null ? PoseHandoff.savedAlliance() : Alliance.RED;
        double[] saved = PoseHandoff.savedPose();
        PoseHandoff.clearPose();
        boolean poseFromAuto = saved != null;
        localizer.setPose(poseFromAuto ? new Pose(saved[0], saved[1], saved[2])
                : MainHorsTeleOp.defaultStartPose(alliance));

        while (opModeInInit()) {
            Alliance picked = gamepad1.dpad_left ? Alliance.RED : gamepad1.dpad_right ? Alliance.BLUE : alliance;
            if (picked != alliance) {
                alliance = picked;
                if (!poseFromAuto) localizer.setPose(MainHorsTeleOp.defaultStartPose(alliance));
            }
            telemetry.addData("Alliance", "%s (dpad left RED / right BLUE)", alliance);
            telemetry.addData("Pose", poseFromAuto ? "from the auto" : "default start");
            telemetry.update();
        }

        FieldTargets.Cell cell = FieldTargets.upCellAtKickoff(alliance);
        boolean shooterToggled = false;
        boolean wasFull = false;
        boolean dpadDownLast = false, dpadLeftLast = false, dpadRightLast = false;
        boolean xLast = false, xArmed = false;
        ElapsedTime xHold = new ElapsedTime();

        while (opModeIsActive()) {
            localizer.update();
            Pose pose = localizer.pose();
            cell = FieldTargets.cellForHalf(pose.y(), cell);

            robot.drive.setDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, 1.0);

            // ----- X held RESET_HOLD_S in the reset corner (the same spot as V1): the pose becomes
            // the reset spot, the turret centres, and both lights blink blue three times. -----
            boolean xNow = gamepad1.x;
            if (xNow && !xLast) {
                xHold.reset();
                xArmed = true;
            }
            if (!xNow) xArmed = false;
            if (xArmed && xHold.seconds() >= MainHorsTeleOp.RESET_HOLD_S) {
                xArmed = false;
                localizer.setPose(MainHorsTeleOp.resetPose(alliance));
                pose = localizer.pose();
                robot.lights.blinkBlue();
                gamepad1.rumble(120);
            }
            xLast = xNow;

            // ----- Turret + shooter (the turret stays centred while the reset blink runs) -----
            boolean aiming = gamepad1.left_trigger > TRIGGER;
            boolean reachable = true;
            if (robot.lights.isBlinking()) {
                robot.turret.setAngleDeg(0.0);
            } else if (aiming) {
                double[] target = FieldTargets.cellAimPoint(alliance, cell);
                reachable = robot.turret.aimAt(pose.x(), pose.y(), pose.heading(), target[0], target[1]);
            } else {
                robot.turret.setAngleDeg(0.0);
            }
            if (gamepad1.dpad_down && !dpadDownLast) shooterToggled = !shooterToggled;
            if (gamepad1.dpad_left && !dpadLeftLast) robot.shooter.adjustTargetRpm(-MechanismConstants.SHOOTER_TRIM_STEP_RPM);
            if (gamepad1.dpad_right && !dpadRightLast) robot.shooter.adjustTargetRpm(MechanismConstants.SHOOTER_TRIM_STEP_RPM);
            robot.shooter.setShooterOn(aiming || shooterToggled);

            // ----- Intake / transfer -----
            boolean firing = gamepad1.right_bumper;
            if (gamepad1.a) {
                robot.intake.outtake();
                robot.transfer.setPower(-V2Constants.TRANSFER_FEED_POWER);
            } else {
                boolean intaking = gamepad1.right_trigger > TRIGGER;
                robot.intake.setPower(intaking || firing ? IntakeController.INTAKE_POWER : 0.0);
                if (firing) robot.transfer.feed();
                else robot.transfer.setPower(intaking ? V2Constants.TRANSFER_INTAKE_POWER : 0.0);
            }
            robot.gate.setClosed(!firing);   // only open while firing
            if (firing) robot.intakeFull.emptied();

            robot.updateMechanisms();

            boolean full = robot.intakeFull.isFull();
            if (full && !wasFull) gamepad1.rumble(300);
            wasFull = full;

            boolean ready = robot.shooter.isAtTarget() && robot.turret.isOnTarget();
            telemetry.addData("Shot", !reachable ? "OUT OF TURRET RANGE: turn the robot"
                    : ready ? "READY" : robot.shooter.isShooterOn() ? "spinning up / turning" : "off");
            telemetry.addData("Shooter", "%.0f / %.0f rpm", robot.shooter.getCurrentRpm(), robot.shooter.getTargetRpm());
            telemetry.addData("Turret", "cmd %.1f deg, est %.1f deg", robot.turret.commandDeg(),
                    robot.turret.estimatedAngleDeg());
            telemetry.addData("Hopper", robot.intakeFull.isFull() ? "FULL" : "not full");
            telemetry.addData("Intake amps", "%.2f (full at %.2f)", robot.intakeFull.amps(),
                    IntakeCurrentSensor.thresholdAmps());
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg  (%s %s cell)", pose.x(), pose.y(),
                    Math.toDegrees(pose.heading()), alliance, cell);
            telemetry.update();

            dpadDownLast = gamepad1.dpad_down;
            dpadLeftLast = gamepad1.dpad_left;
            dpadRightLast = gamepad1.dpad_right;
        }
        robot.stop();
    }
}
