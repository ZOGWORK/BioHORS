package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Finds the points for the distance table, aim/ShotTable (the team, 2026-12-31): drive somewhere, set the
 * speed and the hood by hand until the shots go in, save the point. The Comp TeleOp (V2TeleOp) with these
 * differences:
 *   - it starts in MANUAL, the turret locked forward (a double tap of X leaves it, as always);
 *   - the speed and the hood stay where the driver puts them, whatever the distance;
 *   - gamepad1 dpad left / right: the speed, {@link #RPM_STEP} slower / faster;
 *   - gamepad1 left / right bumper: the hood servo, {@link #HOOD_STEP} up / down in servo units. A lower
 *     number should lift the hood (subsystems/V2Constants.HOOD_POS_AT_15): NEEDS CHECKING on the robot;
 *   - dpad up: save the point (distance, speed, hood); the screen lists them and the match log keeps them;
 *   - gamepad1 left trigger: outtake at once, in MANUAL too, so there is no chassis auto-aim here.
 * Not for matches.
 */
@TeleOp(name = "🐝 Regression TeleOp")
public class RegressionTeleOp extends V2TeleOp {

    /** One dpad press, rpm. SET BY HAND (2026-12-31): finer than the Comp TeleOp's 50. */
    public static double RPM_STEP = 20.0;
    /** One bumper press, servo units: about 1.5 deg of hood if the gears are 1:1 on a 300 deg servo
     *  (V2Constants.HOOD_POS_AT_15). PLACEHOLDER: NEEDS MEASUREMENT. */
    public static double HOOD_STEP = 0.005;
    /** The bumpers stop this far either side of V2Constants.HOOD_POS_AT_25, servo units, so held presses
     *  cannot grind the hood into its stop for long: about 15 deg, and it travels 10. PLACEHOLDER. */
    public static double HOOD_REACH = 0.05;

    @Override
    protected boolean findingShots() {
        return true;
    }
}
