package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.panels.PanelsPages;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * Mesh the V2 turret gears, then check its limits. Only the turret servo is used.
 *
 * INIT: the servo goes to the turret's forward position (TURRET_CENTRE_POS, 0.5: its middle) and holds
 * it. Put the gears on with the shooter pointing straight forward.
 *
 * After PLAY (gamepad1), the turret moves slowly (SWEEP_DEG_PER_S) toward:
 *   Dpad left .... the left limit (TURRET_MAX_DEG, +155: counter-clockwise seen from above)
 *   Dpad right ... the right limit (TURRET_MIN_DEG, -155: clockwise seen from above)
 *   A ............ forward (0)
 *   Bumpers ...... 5 deg left / right of where it is now
 *
 * Direction check: dpad left must turn the turret LEFT. If it turns right, flip
 * TURRET_DIRECTION in V2Constants.
 *
 * The servo goes through TurretController, so the direction, the 600-2400 us pulse range and the
 * soft limits are the same ones the teleop and the auto use.
 */
@TeleOp(name = "Turret Mesh", group = "Setup")
public class TurretMesh extends LinearOpMode {

    /** How fast the turret is walked to a target here, deg/s. SET BY HAND: slow, to watch the wires. */
    public static double SWEEP_DEG_PER_S = 45.0;
    /** One bumper press, deg. SET BY HAND. */
    public static double NUDGE_DEG = 5.0;

    @Override
    public void runOpMode() {
        PanelsPages.sync();
        Servo servo = hardwareMap.get(Servo.class, V2Constants.TURRET_NAME);
        TurretController turret = new TurretController(servo);   // goes to 0 deg (forward)

        while (opModeInInit()) {
            turret.setAngleDeg(0.0);
            turret.update();
            telemetry.addLine("MESH NOW: shooter pointing straight forward");
            addServoLine(turret, servo);
            telemetry.update();
        }

        double targetDeg = 0.0, commandDeg = 0.0;
        boolean lbLast = false, rbLast = false;
        ElapsedTime loop = new ElapsedTime();
        while (opModeIsActive()) {
            double dt = loop.seconds();
            loop.reset();
            PanelsPages.sync();   // the limits, live
            if (gamepad1.dpad_left) targetDeg = TurretController.maxDeg();
            if (gamepad1.dpad_right) targetDeg = TurretController.minDeg();
            if (gamepad1.a) targetDeg = 0.0;
            if (gamepad1.left_bumper && !lbLast) targetDeg = commandDeg + NUDGE_DEG;
            if (gamepad1.right_bumper && !rbLast) targetDeg = commandDeg - NUDGE_DEG;
            lbLast = gamepad1.left_bumper;
            rbLast = gamepad1.right_bumper;
            targetDeg = Math.max(TurretController.minDeg(), Math.min(TurretController.maxDeg(), targetDeg));

            double step = SWEEP_DEG_PER_S * dt;
            commandDeg += Math.max(-step, Math.min(step, targetDeg - commandDeg));
            turret.setAngleDeg(commandDeg);
            turret.update();

            telemetry.addLine("dpad left = left limit, dpad right = right limit, A = forward, bumpers = 5 deg");
            telemetry.addLine("dpad left must turn it LEFT; if not, flip TURRET_DIRECTION");
            telemetry.addData("Target (deg, + = left)", "%.0f", targetDeg);
            addServoLine(turret, servo);
            telemetry.update();
        }
    }

    private void addServoLine(TurretController turret, Servo servo) {
        telemetry.addData("Turret command (deg)", "%.1f  (limits %.0f .. %.0f)",
                turret.commandDeg(), TurretController.minDeg(), TurretController.maxDeg());
        telemetry.addData("Servo position", "%.3f", servo.getPosition());
    }
}
