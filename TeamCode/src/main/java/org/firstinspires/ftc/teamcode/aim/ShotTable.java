package org.firstinspires.ftc.teamcode.aim;

/**
 * The adjustable hood's shot table: how far the turret pivot is from the cell's aim point (inches,
 * TurretController.distanceToTargetIn) to a hood angle and a flywheel speed. Straight lines between
 * the rows; beyond the ends the end row holds. V2TeleOp uses it with V2Constants.SHOT_TABLE_ENABLED.
 *
 * SET FROM SIM (ShotTableTest, 2026-12-24): real-ball physics into the hive, the ball leaving where the
 * CAD says ("Main Zeke V3.step", hood 15 to 25 deg back from vertical). Each row sits in the middle of
 * the speeds that score from every side up to 60 deg off the cell's straight-on line. The angles
 * should hold on the robot. The speeds rest on ShotModel.V2_GRIP_EFFICIENCY, which was matched to the
 * OLD shooter: NEEDS MEASUREMENT. Shoot from two or three distances, then set RPM_SCALE.
 */
public final class ShotTable {

    /** Turret pivot to the cell's aim point, inches, ascending. */
    public static double[] DISTANCE_IN = {36, 40, 44, 48, 52, 56, 60, 64, 68, 72};
    /** Degrees back from vertical at each distance. SET FROM SIM. */
    public static double[] HOOD_DEG = {15, 15, 17, 18, 19, 21, 23, 24, 25, 25};
    /** Flywheel rpm at each distance, before RPM_SCALE. SET FROM SIM. */
    public static double[] RPM = {3180, 3180, 3190, 3220, 3250, 3270, 3280, 3320, 3330, 3350};
    /** Multiplies every speed in the table: the one number to change after real shots (slip, wheel
     *  wear, compression). Live in Panels. SET BY HAND (the team, 2026-12-31: "more rpm", the last ball falls
     *  short). Their logs that day: the four balls take the wheel from 3250 to about 2800 rpm with both motors
     *  already at full power, so kP and kF cannot help that ball; a higher start, or a slower feed, can. */
    public static double RPM_SCALE = 1.04;
    /** The distance used with no usable pose and in MANUAL, inches: the middle of the usual range.
     *  SET BY HAND. */
    public static double DEFAULT_DISTANCE_IN = 52.0;

    private ShotTable() {
    }

    /** The hood angle for a shot from this far, degrees back from vertical. NaN: the default distance. */
    public static double hoodDegAt(double distanceIn) {
        return at(HOOD_DEG, distanceIn);
    }

    /** The flywheel speed for a shot from this far, rpm, in steps of 10 so a creeping robot does not
     *  change the target every loop. NaN: the default distance. */
    public static double rpmAt(double distanceIn) {
        return Math.round(at(RPM, distanceIn) * RPM_SCALE / 10.0) * 10.0;
    }

    private static double at(double[] values, double distanceIn) {
        double d = Double.isNaN(distanceIn) ? DEFAULT_DISTANCE_IN : distanceIn;
        int last = DISTANCE_IN.length - 1;
        if (d <= DISTANCE_IN[0]) return values[0];
        for (int i = 1; i <= last; i++) {
            if (d <= DISTANCE_IN[i]) {
                double f = (d - DISTANCE_IN[i - 1]) / (DISTANCE_IN[i] - DISTANCE_IN[i - 1]);
                return values[i - 1] + f * (values[i] - values[i - 1]);
            }
        }
        return values[last];
    }
}
