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
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * V2 teleop: one pollen shooter on a turret. The turret aims, so the chassis does not have to.
 *
 * Controls (gamepad1):
 *   Left stick ............ drive (forward / strafe); right stick X turns
 *   (always) .............. the turret tracks our hive's cell on this half of the field
 *   Right / left bumper ... nudge the turret's aim RIGHT / LEFT by TURRET_NUDGE_STEP_DEG a press, up
 *                           to TURRET_NUDGE_MAX_DEG either way. The nudge stays until an X reset.
 *   B ..................... FIRE toggle: opens the gate and runs the intake and transfer into the
 *                           shooter; B again closes it. The driver decides; the telemetry says
 *                           READY when the shooter is at speed and the turret on target.
 *   Y ..................... VOLLEY (VolleySequence, as V1): shooter on, and once it is at speed (or
 *                           after VolleySequence.SPINUP_TIMEOUT_S) the gate opens and the intake
 *                           and transfer feed for VolleySequence.FIRE_WINDOW_S, then it closes.
 *                           Y again cancels.
 *   A ..................... nothing.
 *   Right trigger ......... intake in (the transfer runs at TRANSFER_INTAKE_POWER meanwhile)
 *   Left trigger (hold) ... outtake: intake and transfer both run out
 *   (always, from PLAY) ... the shooter spins at SHOOTER_IDLE_RPM, and at full speed (its target,
 *                           dpad left / right trim it) while any pollen is aboard, while firing, and
 *                           through a Y volley. Never off in teleop. At PLAY the intake and transfer
 *                           run inward for BALL_PROBE_S to find out whether pollen is aboard
 *                           (TransferBallSensor); a driver's intake, outtake or fire ends it early.
 *   Dpad down ............. full speed on / off regardless of pollen (idle again when off)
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
// No group: ungrouped OpModes are listed first on the Driver Station.
@TeleOp(name = "🐝 V2 TeleOp")
public class V2TeleOp extends LinearOpMode {

    private static final double TRIGGER = 0.3;

    /** One bumper press turns the turret's aim this far, degrees. CARRIED OVER (V1's AIM_NUDGE_STEP_RAD, 1 deg). */
    public static double TURRET_NUDGE_STEP_DEG = 1.0;
    /** The nudge stops at this many degrees either way. CARRIED OVER (V1's AIM_NUDGE_MAX_RAD, 10 deg). */
    public static double TURRET_NUDGE_MAX_DEG = 10.0;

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
        boolean forceFull = false;   // dpad down
        double fullRpm = robot.shooter.getTargetRpm();
        ElapsedTime sincePlay = new ElapsedTime();
        boolean probeDone = false;   // the PLAY check, once over, stays over
        boolean wasFull = false;
        boolean dpadDownLast = false, dpadLeftLast = false, dpadRightLast = false;
        boolean xLast = false, xArmed = false;
        boolean lbLast = false, rbLast = false, bLast = false, yLast = false;
        boolean gateToggledOpen = false;
        double nudgeDeg = 0.0;   // + = left (CCW), like the turret's own degrees
        VolleySequence volley = new VolleySequence();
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
                nudgeDeg = 0.0;
                robot.lights.blinkBlue();
                gamepad1.rumble(120);
            }
            xLast = xNow;

            // ----- Turret + shooter (the turret stays centred while the reset blink runs) -----
            // The turret always aims at our hive's cell, plus the driver's bumper nudge.
            if (gamepad1.left_bumper && !lbLast) nudgeDeg = Math.min(TURRET_NUDGE_MAX_DEG, nudgeDeg + TURRET_NUDGE_STEP_DEG);
            if (gamepad1.right_bumper && !rbLast) nudgeDeg = Math.max(-TURRET_NUDGE_MAX_DEG, nudgeDeg - TURRET_NUDGE_STEP_DEG);
            boolean reachable = true;
            if (robot.lights.isBlinking()) {
                robot.turret.setAngleDeg(0.0);
            } else {
                double[] target = FieldTargets.cellAimPoint(alliance, cell);
                reachable = robot.turret.setAngleDeg(TurretController.angleToTargetDeg(
                        pose.x(), pose.y(), pose.heading(), target[0], target[1]) + nudgeDeg);
            }
            if (gamepad1.dpad_down && !dpadDownLast) forceFull = !forceFull;
            if (gamepad1.dpad_left && !dpadLeftLast) fullRpm = Math.max(0.0, fullRpm - MechanismConstants.SHOOTER_TRIM_STEP_RPM);
            if (gamepad1.dpad_right && !dpadRightLast) fullRpm += MechanismConstants.SHOOTER_TRIM_STEP_RPM;
            if (gamepad1.y && !yLast) volley.press();

            // ----- Intake / transfer: B toggles firing; the Y volley fires for its window -----
            if (gamepad1.b && !bLast) gateToggledOpen = !gateToggledOpen;
            boolean firing = gateToggledOpen || volley.requestsGates();
            boolean outtaking = gamepad1.left_trigger > TRIGGER;
            boolean intaking = gamepad1.right_trigger > TRIGGER;
            if (outtaking || intaking || firing || sincePlay.seconds() >= V2Constants.BALL_PROBE_S) probeDone = true;
            boolean probing = !probeDone;
            if (outtaking) {   // hold: outtake
                robot.intake.outtake();
                robot.transfer.setPower(-V2Constants.TRANSFER_FEED_POWER);
            } else {
                robot.intake.setPower(intaking || firing || probing ? IntakeController.INTAKE_POWER : 0.0);
                if (firing) robot.transfer.feed();
                else robot.transfer.setPower(intaking || probing ? V2Constants.TRANSFER_INTAKE_POWER : 0.0);
            }
            robot.gate.setClosed(!firing);   // only open while firing
            if (firing) {
                robot.intakeFull.emptied();
                robot.pollenAboard.emptied();
            }

            // ----- Shooter: always spinning; full speed with pollen aboard, firing, a volley or dpad down -----
            boolean fullSpeed = forceFull || firing || volley.running()
                    || robot.pollenAboard.anyAboard() || robot.intakeFull.isFull();
            robot.shooter.setTargetRpm(fullSpeed ? fullRpm : Math.min(V2Constants.SHOOTER_IDLE_RPM, fullRpm));
            robot.shooter.setShooterOn(true);

            robot.updateMechanisms();
            volley.update(robot.shooter.isAtTarget());

            boolean full = robot.intakeFull.isFull();
            if (full && !wasFull) gamepad1.rumble(300);
            wasFull = full;

            boolean ready = fullSpeed && robot.shooter.isAtTarget() && robot.turret.isOnTarget();
            telemetry.addData("Shot", !reachable ? "OUT OF TURRET RANGE: turn the robot"
                    : ready ? "READY" : fullSpeed ? "spinning up / turning" : "idle (no pollen)");
            telemetry.addData("Shooter", "%.0f / %.0f rpm  %s", robot.shooter.getCurrentRpm(), robot.shooter.getTargetRpm(),
                    fullSpeed ? "FULL" : "IDLE");
            Boolean aboard = robot.pollenAboard.loaded();
            telemetry.addData("Pollen aboard", "%s%s  (transfer speed %.2f of empty; loaded under %.2f)",
                    aboard == null ? "not known yet" : aboard ? "YES" : "no", probing ? ", checking" : "",
                    robot.pollenAboard.speedFraction(), V2Constants.TRANSFER_LOADED_SPEED_FRACTION);
            telemetry.addData("Turret", "cmd %.1f deg, est %.1f deg, nudge %+.0f deg", robot.turret.commandDeg(),
                    robot.turret.estimatedAngleDeg(), nudgeDeg);
            telemetry.addData("Gate", firing ? (volley.requestsGates() ? "OPEN (Y volley)" : "OPEN (B)")
                    : volley.running() ? "Y volley: spinning up" : "closed");
            telemetry.addData("Hopper", robot.intakeFull.isFull() ? "FULL" : "not full");
            telemetry.addData("Intake amps", "%.2f (full at %.2f)", robot.intakeFull.amps(),
                    IntakeCurrentSensor.thresholdAmps());
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg  (%s %s cell)", pose.x(), pose.y(),
                    Math.toDegrees(pose.heading()), alliance, cell);
            telemetry.update();

            dpadDownLast = gamepad1.dpad_down;
            lbLast = gamepad1.left_bumper;
            rbLast = gamepad1.right_bumper;
            bLast = gamepad1.b;
            yLast = gamepad1.y;
            dpadLeftLast = gamepad1.dpad_left;
            dpadRightLast = gamepad1.dpad_right;
        }
        robot.stop();
    }
}
