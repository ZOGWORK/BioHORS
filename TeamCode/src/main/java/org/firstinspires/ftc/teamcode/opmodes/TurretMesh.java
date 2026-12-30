package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.panels.PanelsPages;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.TurretGuard;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

import java.util.Locale;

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
 *   X ............ after a jam (TurretGuard let the servo go): try again from where it is
 *   B ............ jam protection off for this run, to calibrate a new Axon
 *
 * Calibrating the Axon's position wire (docs/TUNING.md 8g): let it stop at forward, at the left limit and at
 * the right limit. The screen then shows the two numbers for V2Constants.TURRET_SENSE_*.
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

    /** At rest this long, the wire's voltage is that angle's, seconds. SET BY HAND. */
    static final double SETTLED_S = 1.0;

    /** The wire's volts at rest at the right limit, forward and the left limit; NaN until seen. */
    private final double[] restVolts = {Double.NaN, Double.NaN, Double.NaN};

    @Override
    public void runOpMode() {
        PanelsPages.sync();
        Servo servo = hardwareMap.get(Servo.class, V2Constants.TURRET_NAME);
        TurretGuard guard = TurretGuard.fromConfig(hardwareMap);
        TurretController turret = new TurretController(servo, guard);   // goes to 0 deg (forward)

        while (opModeInInit()) {
            turret.setAngleDeg(0.0);
            turret.update();
            telemetry.addLine("MESH NOW: shooter pointing straight forward");
            addServoLine(turret, servo);
            telemetry.update();
        }

        double targetDeg = 0.0, commandDeg = 0.0;
        boolean lbLast = false, rbLast = false;
        ElapsedTime loop = new ElapsedTime(), atRest = new ElapsedTime();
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
            if (gamepad1.b) guard.switchOff();
            if (turret.jammed()) {
                targetDeg = commandDeg = turret.setpointDeg();   // stay where it is
                if (gamepad1.x) turret.retry();
            }
            targetDeg = Math.max(TurretController.minDeg(), Math.min(TurretController.maxDeg(), targetDeg));

            double step = SWEEP_DEG_PER_S * dt;
            commandDeg += Math.max(-step, Math.min(step, targetDeg - commandDeg));
            turret.setAngleDeg(commandDeg);
            turret.update();
            if (turret.jammed() || commandDeg != targetDeg || turret.setpointDeg() != targetDeg) atRest.reset();
            if (atRest.seconds() >= SETTLED_S) {
                if (targetDeg == TurretController.minDeg()) restVolts[0] = guard.volts();
                if (targetDeg == 0.0) restVolts[1] = guard.volts();
                if (targetDeg == TurretController.maxDeg()) restVolts[2] = guard.volts();
            }

            if (turret.jammed()) telemetry.addLine("#### JAMMED: the servo is OFF. Clear it, then X to try again ####");

            telemetry.addLine("dpad left = left limit, dpad right = right limit, A = forward, bumpers = 5 deg");
            telemetry.addLine("dpad left must turn it LEFT; if not, flip TURRET_DIRECTION");
            telemetry.addData("Target (deg, + = left)", "%.0f", targetDeg);
            addServoLine(turret, servo);
            addWireLines(guard, turret);
            telemetry.update();
        }
    }

    private void addWireLines(TurretGuard guard, TurretController turret) {
        if (Double.isNaN(guard.volts())) {
            telemetry.addData("Jam protection", "OFF: no \"%s\" analog input in the configuration", V2Constants.TURRET_SENSE_NAME);
            return;
        }
        telemetry.addData("Jam protection", !guard.active() ? "OFF: not calibrated, or switched off"
                : Double.isNaN(turret.measuredDeg()) ? "NO READING: check the wire, or calibrate"
                : String.format(Locale.ROOT, "ON, turret really at %.1f deg", turret.measuredDeg()));
        telemetry.addData("Position wire", "%.3f V now | right %.3f, forward %.3f, left %.3f",
                guard.volts(), restVolts[0], restVolts[1], restVolts[2]);
        if (Double.isNaN(restVolts[0] + restVolts[1] + restVolts[2])) {
            telemetry.addLine("To calibrate: stop 1 s at forward (A), the left limit and the right limit");
            return;
        }
        double[] c = TurretGuard.calibrate(TurretController.minDeg(), restVolts[0], restVolts[1],
                TurretController.maxDeg(), restVolts[2]);
        if (c == null) {
            telemetry.addLine("CALIBRATION BAD: the three voltages are not on a line. Check the wire and that it reached each spot");
        } else {
            telemetry.addData("SEND THIS", "TURRET_SENSE_FORWARD_VOLTS = %.4f, TURRET_SENSE_DEG_PER_VOLT = %.2f", c[0], c[1]);
        }
    }

    private void addServoLine(TurretController turret, Servo servo) {
        telemetry.addData("Turret command (deg)", "%.1f  (limits %.0f .. %.0f)",
                turret.commandDeg(), TurretController.minDeg(), TurretController.maxDeg());
        telemetry.addData("Servo position", "%.3f", servo.getPosition());
    }
}
