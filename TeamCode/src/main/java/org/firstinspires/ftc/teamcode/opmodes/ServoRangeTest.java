package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * Measure how far ONE servo really turns, to check it against the spec (goBILDA 2000 series in
 * servo mode: 300 deg on a 500-2500 us pulse, 0.15 deg per us).
 *
 * Bench test: take the servo OFF the turret (horn only, no load), or at least unplug the other
 * turret servo, so nothing fights it. Only the picked servo is driven; its direction is left at
 * FORWARD and no trim is added.
 *
 * INIT (gamepad1):
 *   X / B ........ pick the servo (turretLeft, turretRight, gate, flowerLeft, flowerRight)
 * After PLAY (gamepad1):
 *   Dpad up / down ... next / previous position: 0, 0.25, 0.5, 0.75, 1
 *   A ................ switch the pulse range: goBILDA 500-2500 us  <->  the SDK default 600-2400 us
 *
 * How to read it: mark the horn at position 0, step to 1, and measure the angle between. The
 * screen shows what the spec says it should be. If the real angle is far short, try another port
 * and another servo. The screen also reads the pulse range back from the hub: if it does not say
 * what was asked for, the port is not taking the setting.
 */
@TeleOp(name = "Servo Range Test", group = "Setup")
public class ServoRangeTest extends LinearOpMode {

    /** The servos this test can pick, by their Robot Controller names. */
    static final String[] NAMES = {
            V2Constants.TURRET_LEFT_NAME, V2Constants.TURRET_RIGHT_NAME, "gate", "flowerLeft", "flowerRight"};
    /** The positions it steps through. */
    static final double[] POSITIONS = {0.0, 0.25, 0.5, 0.75, 1.0};
    /** SPEC (goBILDA 2000 series, servo mode): 0.15 deg per microsecond of pulse. */
    static final double SPEC_DEG_PER_US = 0.15;
    /** SPEC: the SDK's default servo pulse range, microseconds. */
    static final double SDK_LOW_US = 600.0, SDK_HIGH_US = 2400.0;

    @Override
    public void runOpMode() {
        int pick = 0;
        boolean xLast = false, bLast = false;
        while (opModeInInit()) {
            if (gamepad1.x && !xLast) pick = (pick + NAMES.length - 1) % NAMES.length;
            if (gamepad1.b && !bLast) pick = (pick + 1) % NAMES.length;
            xLast = gamepad1.x;
            bLast = gamepad1.b;
            telemetry.addLine("SERVO RANGE TEST: one servo, off the turret or with the other unplugged");
            telemetry.addData("Servo (X / B to change)", NAMES[pick]);
            telemetry.addLine("Nothing moves until PLAY");
            telemetry.update();
        }
        if (isStopRequested()) return;

        Servo servo;
        try {
            servo = hardwareMap.get(Servo.class, NAMES[pick]);
        } catch (RuntimeException e) {
            telemetry.addLine("No servo named " + NAMES[pick] + " in this configuration");
            telemetry.update();
            while (opModeIsActive()) idle();
            return;
        }
        servo.setDirection(Servo.Direction.FORWARD);

        boolean wide = true;
        int step = 2;   // start in the middle, 0.5
        boolean upLast = false, downLast = false, aLast = false;
        applyRange(servo, wide);
        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !upLast) step = Math.min(POSITIONS.length - 1, step + 1);
            if (gamepad1.dpad_down && !downLast) step = Math.max(0, step - 1);
            if (gamepad1.a && !aLast) {
                wide = !wide;
                applyRange(servo, wide);
            }
            upLast = gamepad1.dpad_up;
            downLast = gamepad1.dpad_down;
            aLast = gamepad1.a;

            double pos = POSITIONS[step];
            servo.setPosition(pos);

            double low = wide ? V2Constants.SERVO_PWM_LOW_US : SDK_LOW_US;
            double high = wide ? V2Constants.SERVO_PWM_HIGH_US : SDK_HIGH_US;
            double pulseUs = low + pos * (high - low);
            telemetry.addData("Servo", NAMES[pick]);
            telemetry.addData("Position (dpad up / down)", "%.2f", pos);
            telemetry.addData("Pulse asked for (A to switch)", "%.0f - %.0f us (%s)",
                    low, high, wide ? "goBILDA" : "SDK default");
            telemetry.addData("Pulse range on the hub", readBack(servo));
            telemetry.addData("This position's pulse", "%.0f us", pulseUs);
            telemetry.addData("Spec: horn from position 0", "%.0f deg", (pulseUs - low) * SPEC_DEG_PER_US);
            telemetry.addData("Spec: 0 to 1", "%.0f deg", (high - low) * SPEC_DEG_PER_US);
            telemetry.addLine("Measure the horn's angle from position 0 to 1 and compare");
            telemetry.update();
        }
    }

    private static void applyRange(Servo servo, boolean wide) {
        if (!(servo instanceof PwmControl)) return;
        ((PwmControl) servo).setPwmRange(wide
                ? new PwmControl.PwmRange(V2Constants.SERVO_PWM_LOW_US, V2Constants.SERVO_PWM_HIGH_US)
                : new PwmControl.PwmRange(SDK_LOW_US, SDK_HIGH_US));
    }

    /** What the hub says the pulse range is, read back after setting it. */
    private static String readBack(Servo servo) {
        if (!(servo instanceof PwmControl)) return "CANNOT SET: this port has no pulse-range control";
        PwmControl.PwmRange r = ((PwmControl) servo).getPwmRange();
        return String.format("%.0f - %.0f us", r.usPulseLower, r.usPulseUpper);
    }
}
