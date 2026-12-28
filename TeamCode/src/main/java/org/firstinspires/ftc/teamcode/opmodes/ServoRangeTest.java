package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * Measure how far ONE servo really turns, to check it against the spec:
 * the turret's Axon MAX MK2 350 deg (0.175 deg per us), a goBILDA 2000 series 300 deg (0.15 deg per
 * us). The turret's real angle, on 600-2400 us, goes in V2Constants.SERVO_RANGE_DEG.
 *
 * The turret's servo starts on 600-2400 us, the range the turret uses; the others start on the full
 * 500-2500 us. At 2500 us the robot's own Axon spins without stopping (the team, 2026-12-27), so for
 * the turret A goes to 500-2450 us instead: a bench trial, not a range the turret uses. The hood's
 * servo starts on 600-2400 us too: the robot drives it on that range, so its positions must be found on it.
 *
 * Bench test: take the servo OFF the turret (horn only, no load): it turns past the turret's
 * soft limits. Only the picked servo is driven; its direction is left at
 * FORWARD and no trim is added.
 *
 * INIT (gamepad1):
 *   X / B ........ pick the servo (turretServo = the turret, gate, flowerLeft, flowerRight, hoodServo)
 * After PLAY (gamepad1):
 *   Dpad up / down ... next / previous position: 0, 0.25, 0.5, 0.75, 1
 *   Bumpers .......... 0.01 lower / higher, to find an exact position (the hood's two ends)
 *   A ................ switch the pulse range: full 500-2500 us (turret: 500-2450)  <->  600-2400 us (the SDK default)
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
            V2Constants.TURRET_NAME, "gate", "flowerLeft", "flowerRight", V2Constants.HOOD_NAME};
    /** The positions it steps through. */
    static final double[] POSITIONS = {0.0, 0.25, 0.5, 0.75, 1.0};
    /** One bumper press. SET BY HAND. */
    static final double FINE_STEP = 0.01;
    /** SPEC, degrees per microsecond of pulse: goBILDA 2000 series, and the turret's Axon MAX MK2. */
    static final double GOBILDA_DEG_PER_US = 0.15, AXON_DEG_PER_US = 0.175;
    /** SPEC: the SDK's default servo pulse range, microseconds. */
    static final double SDK_LOW_US = 600.0, SDK_HIGH_US = 2400.0;
    /** SPEC: the full pulse range of both kinds of servo, microseconds. */
    static final double FULL_LOW_US = 500.0, FULL_HIGH_US = 2500.0;
    /** The turret Axon's highest pulse here, microseconds: short of the 2500 it spins at. NEEDS CHECKING
     *  on the bench that it holds still at 2450 (the team asked to try it, 2026-12-27). */
    static final double TURRET_TRIAL_HIGH_US = 2450.0;

    @Override
    public void runOpMode() {
        int pick = 0;
        boolean xLast = false, bLast = false;
        while (opModeInInit()) {
            if (gamepad1.x && !xLast) pick = (pick + NAMES.length - 1) % NAMES.length;
            if (gamepad1.b && !bLast) pick = (pick + 1) % NAMES.length;
            xLast = gamepad1.x;
            bLast = gamepad1.b;
            telemetry.addLine("SERVO RANGE TEST: one servo, off the turret");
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

        boolean turret = NAMES[pick].equals(V2Constants.TURRET_NAME);
        double fullHigh = turret ? TURRET_TRIAL_HIGH_US : FULL_HIGH_US;
        boolean wide = !turret && !NAMES[pick].equals(V2Constants.HOOD_NAME);
        double pos = 0.5;   // start in the middle
        boolean upLast = false, downLast = false, aLast = false, lbLast = false, rbLast = false;
        applyRange(servo, wide, fullHigh);
        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !upLast) pos = nextPosition(pos, +1);
            if (gamepad1.dpad_down && !downLast) pos = nextPosition(pos, -1);
            if (gamepad1.right_bumper && !rbLast) pos = Math.min(1.0, pos + FINE_STEP);
            if (gamepad1.left_bumper && !lbLast) pos = Math.max(0.0, pos - FINE_STEP);
            rbLast = gamepad1.right_bumper;
            lbLast = gamepad1.left_bumper;
            if (gamepad1.a && !aLast) {
                wide = !wide;
                applyRange(servo, wide, fullHigh);
            }
            upLast = gamepad1.dpad_up;
            downLast = gamepad1.dpad_down;
            aLast = gamepad1.a;

            servo.setPosition(pos);

            double low = wide ? FULL_LOW_US : SDK_LOW_US;
            double high = wide ? fullHigh : SDK_HIGH_US;
            double pulseUs = low + pos * (high - low);
            telemetry.addData("Servo", NAMES[pick]);
            telemetry.addData("Position (dpad, bumpers 0.01)", "%.2f", pos);
            telemetry.addData("Pulse asked for (A to switch)", "%.0f - %.0f us (%s)",
                    low, high, !wide ? "SDK default" : turret ? "trial" : "full");
            telemetry.addData("Pulse range on the hub", readBack(servo));
            telemetry.addData("This position's pulse", "%.0f us", pulseUs);
            double degPerUs = turret ? AXON_DEG_PER_US : GOBILDA_DEG_PER_US;
            telemetry.addData("Spec: horn from position 0", "%.0f deg", (pulseUs - low) * degPerUs);
            telemetry.addData("Spec: 0 to 1", "%.0f deg", (high - low) * degPerUs);
            if (turret && wide) telemetry.addLine("WARNING: bench trial only. If it keeps spinning, press STOP");
            telemetry.addLine("Measure the horn's angle from position 0 to 1 and compare");
            telemetry.update();
        }
    }

    /** The next of POSITIONS above (dir +1) or below (-1) this position, or this end. */
    static double nextPosition(double pos, int dir) {
        double best = dir > 0 ? 1.0 : 0.0;
        for (double p : POSITIONS) {
            if (dir > 0 ? p > pos + 1e-6 && p < best : p < pos - 1e-6 && p > best) best = p;
        }
        return best;
    }

    private static void applyRange(Servo servo, boolean wide, double fullHigh) {
        if (!(servo instanceof PwmControl)) return;
        ((PwmControl) servo).setPwmRange(wide
                ? new PwmControl.PwmRange(FULL_LOW_US, fullHigh)
                : new PwmControl.PwmRange(SDK_LOW_US, SDK_HIGH_US));
    }

    /** What the hub says the pulse range is, read back after setting it. */
    private static String readBack(Servo servo) {
        if (!(servo instanceof PwmControl)) return "CANNOT SET: this port has no pulse-range control";
        PwmControl.PwmRange r = ((PwmControl) servo).getPwmRange();
        return String.format("%.0f - %.0f us", r.usPulseLower, r.usPulseUpper);
    }
}
