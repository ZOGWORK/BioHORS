package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.utilities.Edge;

import java.util.Locale;

/**
 * A simple V2 TeleOp for filming a reel: the shooter runs at a speed the driver sets, 10 rpm a
 * press, so shots can be filmed at many speeds. No aim, no volley sequence, no flower bar.
 *
 * gamepad1:
 *   sticks        drive (left: move, right: turn), robot-centric
 *   right trigger intake in (intake and transfer; the pollen stacks against a shut gate)
 *   Y (hold)      shoot: the gate opens and the intake and transfer feed, at once, at whatever
 *                 speed the shooter is at; let go and the gate goes back to where B left it
 *   B             gate open / shut (a toggle)
 *   dpad up/down  shooter +10 / -10 rpm
 *   bumpers       shooter +100 (right) / -100 (left) rpm
 *
 * The shooter spins from PLAY at START_RPM. The turret stays locked forward: aim by turning the
 * robot. The lights cycle yellow, green, purple while the gate is open (B or Y), purple when it is
 * shut.
 */
@Configurable
@TeleOp(name = "Reel Hoop Teleop")
public class ReelHoopTeleOp extends LinearOpMode {

    /** The shooter's speed at PLAY, flywheel rpm. SET BY HAND (the team, 2026-12-20). */
    public static double START_RPM = 2500.0;
    /** One dpad press, rpm. SET BY HAND (the team, 2026-12-20). */
    public static double STEP_RPM = 10.0;
    /** One bumper press, rpm. SET BY HAND: ten dpad presses, for big jumps. */
    public static double BIG_STEP_RPM = 100.0;
    /** Each colour of the open-gate light show, seconds. PLACEHOLDER: pick it on the robot. */
    public static double LIGHT_SHOW_STEP_S = 0.3;
    /** A trigger past this counts as pressed. SET BY HAND. */
    public static double TRIGGER = 0.1;

    @Override
    public void runOpMode() {
        BioHorsV2Robot robot = new BioHorsV2Robot(hardwareMap, telemetry);
        Servo light = hardwareMap.get(Servo.class, V2Constants.LIGHT_NAME);
        double[] show = {V2Constants.LIGHT_YELLOW, V2Constants.LIGHT_GREEN, V2Constants.LIGHT_PURPLE};

        robot.turret.setAngleDeg(0.0);
        robot.gate.setClosed(true);
        light.setPosition(V2Constants.LIGHT_PURPLE);

        while (opModeInInit()) {
            telemetry.addLine("REEL HOOP TELEOP: the shooter spins at PLAY.");
            telemetry.addLine(String.format(Locale.ROOT, "Starts at %.0f rpm. Dpad +/-%.0f, bumpers +/-%.0f.",
                    START_RPM, STEP_RPM, BIG_STEP_RPM));
            telemetry.addLine("Hold Y: shoot. B: gate. Right trigger: intake.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        double rpm = START_RPM;
        boolean gateOpenByB = false;
        Edge up = new Edge(gamepad1.dpad_up);
        Edge down = new Edge(gamepad1.dpad_down);
        Edge bigUp = new Edge(gamepad1.right_bumper);
        Edge bigDown = new Edge(gamepad1.left_bumper);
        Edge bPress = new Edge(gamepad1.b);
        Edge gateOpenEdge = new Edge(false);
        ElapsedTime sinceGateOpened = new ElapsedTime();

        robot.shooter.setTargetRpm(rpm);
        robot.shooter.setShooterOn(true);
        try {
            while (opModeIsActive()) {
                // ----- Speed -----
                if (up.rose(gamepad1.dpad_up)) rpm += STEP_RPM;
                if (down.rose(gamepad1.dpad_down)) rpm -= STEP_RPM;
                if (bigUp.rose(gamepad1.right_bumper)) rpm += BIG_STEP_RPM;
                if (bigDown.rose(gamepad1.left_bumper)) rpm -= BIG_STEP_RPM;
                rpm = Math.max(0.0, rpm);
                robot.shooter.setTargetRpm(rpm);

                // ----- Drive -----
                robot.drive.setDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, 1.0);

                // ----- Gate, shooting, intake -----
                if (bPress.rose(gamepad1.b)) gateOpenByB = !gateOpenByB;
                boolean shooting = gamepad1.y;
                boolean gateOpen = gateOpenByB || shooting;
                robot.gate.setClosed(!gateOpen);
                if (shooting) {
                    robot.intake.setPower(V2Constants.INTAKE_FEED_POWER);
                    robot.transfer.feed();
                } else if (gamepad1.right_trigger > TRIGGER) {
                    robot.intake.setPower(IntakeController.INTAKE_POWER);
                    robot.transfer.setPower(V2Constants.TRANSFER_INTAKE_POWER);
                } else {
                    robot.intake.stop();
                    robot.transfer.stop();
                }

                // ----- Shooter loop, turret estimate, sensors (the lights are ours) -----
                robot.updateMechanisms(false);

                // ----- Lights: the show while the gate is open, from yellow each time it opens -----
                if (gateOpenEdge.rose(gateOpen)) sinceGateOpened.reset();
                if (gateOpen) {
                    int i = (int) (sinceGateOpened.seconds() / LIGHT_SHOW_STEP_S) % show.length;
                    light.setPosition(show[i]);
                } else {
                    light.setPosition(V2Constants.LIGHT_PURPLE);
                }

                // ----- Driver Station -----
                telemetry.addLine(String.format(Locale.ROOT, "Shooter %.0f rpm (now %.0f)%s",
                        rpm, robot.shooter.measuredRpmNow(), robot.shooter.isAtTarget() ? "  AT SPEED" : ""));
                telemetry.addLine("Gate " + (gateOpen ? "OPEN" : "SHUT") + (shooting ? "  SHOOTING" : ""));
                telemetry.addLine("Y shoot | B gate | RT intake | dpad +/-10 | bumpers +/-100");
                telemetry.update();
            }
        } finally {
            robot.stop();
            light.setPosition(V2Constants.LIGHT_OFF);
        }
    }
}
