package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * Turns the hood servo slowly from 0 to 1 so you can see which way it goes, then back to where the robot keeps the
 * hood lowest (V2Constants.HOOD_POS_AT_25) and holds it there to put the hood on (the team, 2026-12-29). HOOD GEAR OFF: 0 to 1 is far past the hood's stops.
 * Only the hood servo is driven, straight from here: no Panels, shot table or motion profile.
 *
 * Nothing moves until PLAY; then it runs by itself. gamepad1:
 *   A ... start again from 0
 *   B ... pause where it is / carry on
 */
@TeleOp(name = "🐝 Hood Sweep", group = "Setup")
public class HoodSweep extends LinearOpMode {

    /** Held at 0 and at 1 for this long, then 0 to 1 in this long; back at the same speed. SET BY HAND, seconds. */
    static final double HOLD_S = 2.0, SWEEP_S = 12.0;
    /** Where it ends up, to mesh the hood all the way down: the position every OpMode holds it at for that. */
    static double meshPos() {
        return Math.max(0.0, Math.min(1.0, V2Constants.HOOD_POS_AT_25));
    }

    /** The position this long into the sweep. */
    static double positionAt(double s) {
        if (s < HOLD_S) return 0.0;
        if (s < HOLD_S + SWEEP_S) return (s - HOLD_S) / SWEEP_S;
        return Math.max(meshPos(), Math.min(1.0, 1.0 - (s - 2 * HOLD_S - SWEEP_S) / SWEEP_S));
    }

    @Override
    public void runOpMode() {
        Servo servo;
        try {
            servo = hardwareMap.get(Servo.class, V2Constants.HOOD_NAME);
        } catch (RuntimeException e) {
            servo = null;
        }
        while (opModeInInit()) {
            telemetry.addLine("HOOD SWEEP: take the hood gear OFF first");
            telemetry.addLine(servo == null ? "NO SERVO named " + V2Constants.HOOD_NAME + " in this configuration"
                    : "PLAY: " + V2Constants.HOOD_NAME + " " + servo.getConnectionInfo() + " turns 0 to 1, then holds " + meshPos());
            telemetry.update();
        }
        ElapsedTime sinceLoop = new ElapsedTime();
        double t = 0.0;
        boolean paused = false, aLast = gamepad1.a, bLast = gamepad1.b;
        while (servo != null && opModeIsActive()) {
            if (!paused) t += sinceLoop.seconds();
            sinceLoop.reset();
            if (gamepad1.a && !aLast) {
                t = 0.0;
                paused = false;
            }
            if (gamepad1.b && !bLast) paused = !paused;
            aLast = gamepad1.a;
            bLast = gamepad1.b;

            double pos = positionAt(t);
            servo.setPosition(pos);

            boolean done = t > 2 * HOLD_S + SWEEP_S && pos == meshPos();
            telemetry.addData("Hood servo", "%.2f", pos);
            telemetry.addLine(paused ? "PAUSED (B to carry on)"
                    : done ? "HOLDING " + meshPos() + ": hood all the way down, up a hair, then put the gear on"
                    : t < HOLD_S ? "at 0, about to start"
                    : t < HOLD_S + SWEEP_S ? "number going UP" : "number coming back down to " + meshPos());
            telemetry.addLine("A = again from 0,  B = pause");
            telemetry.update();
        }
    }
}
