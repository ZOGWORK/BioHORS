package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * Mesh the V2 turret gears, then check its limits. Only the two turret servos are used.
 *
 * INIT: both servos go to the turret's forward position (TURRET_CENTRE_POS, about 0.633) and hold
 * it. Put the gears on with the shooter pointing straight forward.
 *
 * After PLAY (gamepad1), the turret moves slowly (SWEEP_DEG_PER_S) toward:
 *   Dpad left .... the left limit (TURRET_MAX_DEG, +110: counter-clockwise seen from above)
 *   Dpad right ... the right limit (TURRET_MIN_DEG, -190: clockwise seen from above)
 *   A ............ forward (0)
 *   Bumpers ...... 5 deg left / right of where it is now
 *
 * Direction check: dpad left must turn the turret LEFT. If it turns right, set BOTH
 * TURRET_LEFT_DIRECTION and TURRET_RIGHT_DIRECTION to REVERSE in V2Constants, take the gears off,
 * and mesh again at INIT (forward is a different servo position once they are reversed).
 *
 * Both servos go through TurretController, so the directions, the 500-2500 us pulse range, the
 * right servo's trim and the soft limits are the same ones the teleop and the auto use.
 */
@TeleOp(name = "Turret Mesh", group = "Setup")
public class TurretMesh extends LinearOpMode {

    /** How fast the turret is walked to a target here, deg/s. SET BY HAND: slow, to watch the wires. */
    public static double SWEEP_DEG_PER_S = 45.0;
    /** One bumper press, deg. SET BY HAND. */
    public static double NUDGE_DEG = 5.0;

    @Override
    public void runOpMode() {
        Servo left = hardwareMap.get(Servo.class, V2Constants.TURRET_LEFT_NAME);
        Servo right = hardwareMap.get(Servo.class, V2Constants.TURRET_RIGHT_NAME);
        TurretController turret = new TurretController(left, right);   // goes to 0 deg (forward)

        while (opModeInInit()) {
            turret.setAngleDeg(0.0);
            telemetry.addLine("MESH NOW: shooter pointing straight forward");
            addServoLines(turret, left, right);
            telemetry.update();
        }

        double targetDeg = 0.0, commandDeg = 0.0;
        boolean lbLast = false, rbLast = false;
        ElapsedTime loop = new ElapsedTime();
        while (opModeIsActive()) {
            double dt = loop.seconds();
            loop.reset();
            if (gamepad1.dpad_left) targetDeg = V2Constants.TURRET_MAX_DEG;
            if (gamepad1.dpad_right) targetDeg = V2Constants.TURRET_MIN_DEG;
            if (gamepad1.a) targetDeg = 0.0;
            if (gamepad1.left_bumper && !lbLast) targetDeg = commandDeg + NUDGE_DEG;
            if (gamepad1.right_bumper && !rbLast) targetDeg = commandDeg - NUDGE_DEG;
            lbLast = gamepad1.left_bumper;
            rbLast = gamepad1.right_bumper;
            targetDeg = Math.max(V2Constants.TURRET_MIN_DEG, Math.min(V2Constants.TURRET_MAX_DEG, targetDeg));

            double step = SWEEP_DEG_PER_S * dt;
            commandDeg += Math.max(-step, Math.min(step, targetDeg - commandDeg));
            turret.setAngleDeg(commandDeg);

            telemetry.addLine("dpad left = left limit, dpad right = right limit, A = forward, bumpers = 5 deg");
            telemetry.addLine("dpad left must turn it LEFT; if not, REVERSE both turret servos and re-mesh");
            telemetry.addData("Target (deg, + = left)", "%.0f", targetDeg);
            addServoLines(turret, left, right);
            telemetry.update();
        }
    }

    private void addServoLines(TurretController turret, Servo left, Servo right) {
        telemetry.addData("Turret command (deg)", "%.1f  (limits %.0f .. %.0f)",
                turret.commandDeg(), V2Constants.TURRET_MIN_DEG, V2Constants.TURRET_MAX_DEG);
        telemetry.addData("Servo positions", "left %.3f  right %.3f", left.getPosition(), right.getPosition());
    }
}
