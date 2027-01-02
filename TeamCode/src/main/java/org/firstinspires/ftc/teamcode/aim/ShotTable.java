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
     *  wear, compression). Live in Panels. SET BY HAND (the team, 2026-12-31): the 3230 rpm they
     *  trimmed to with the dpad and shot at, against the default row's 3250 (0.994). 1.04 (3380), tried just before,
     *  sent the balls far too high. 0.985 later that day (3200 in MANUAL), then 0.975 (3170), as
     *  nearly every ball still went a little long. Now 0.968, 3150 in MANUAL: CALIBRATED FROM ROBOT, this sim's scoring
     *  speeds fitted to that day's 35 called balls (RobotVolleysTest, docs/data/robot-volleys.csv), all from 49 to 56 in:
     *  other distances rest on the sim's shape. NEEDS CHECKING on the robot. */
    public static double RPM_SCALE = 0.968;
    /** Flywheel rpm at each distance while the hood does NOT move, before RPM_SCALE (the V3 Testing TeleOp's). SET FROM
     *  SIM (ShotTableTest.fixedHoodSweepIsPrinted, hood at 21 deg: the real angle is not measured, but from 52 in out these
     *  also score at 19 to 25), times 3250 / 3190 so that its 52 in row is RPM's: RPM_SCALE, found on the robot from about
     *  there, then holds for both. Closer than 44 in hardly anything scores with the hood this flat: those rows only hold. */
    public static double[] FIXED_HOOD_RPM = {3240, 3240, 3240, 3220, 3250, 3290, 3340, 3390, 3420, 3460};
    /** A distance past this is a lost position, not a shot: the field's corner is 73 in from the cell. SPEC, rounded up. */
    public static final double FARTHEST_SHOT_IN = 80.0;

    /** From here out a shot is far: its feed waits for the wheel after each pollen (V2TeleOp, VolleySequence.pace), and the
     *  wheel is asked for a little more (farExtraRpm). SET BY HAND: every volley that went well on
     *  2026-12-31 was from 49 to 57 in, and 68 in was 2 of 4. */
    public static double FAR_FROM_IN = 62.0;
    /** Extra rpm at FAR_FROM_IN and at the last row, for what the wheel settles under its target. CALIBRATED FROM ROBOT
     *  (V2TeleOp-20261231-173947.rlog, one volley at each end): about 30 under from 57 to 68 in, and 3290 of 3350 from
     *  the corner. NEEDS CHECKING on the robot. */
    public static double[] FAR_EXTRA_RPM = {30.0, 60.0};
    /** A far shot's feed stops when the wheel is this far under the table's speed, and starts again at FAR_GO_RPM under.
     *  SET BY HAND: wider than the hub's 43 rpm velocity step. NEEDS CHECKING. */
    public static double FAR_STOP_RPM = 80.0;
    public static double FAR_GO_RPM = 35.0;

    /** A known distance far enough out for the far shot's feed. */
    public static boolean isFar(double distanceIn) {
        return distanceIn >= FAR_FROM_IN && distanceIn <= FARTHEST_SHOT_IN;   // NaN: false
    }

    /** What to ask of the wheel over the table's speed from this far, rpm: 0 nearer than FAR_FROM_IN. */
    public static double farExtraRpm(double distanceIn) {
        if (!isFar(distanceIn)) return 0.0;
        double last = DISTANCE_IN[DISTANCE_IN.length - 1];
        double f = Math.min(1.0, (distanceIn - FAR_FROM_IN) / (last - FAR_FROM_IN));
        return FAR_EXTRA_RPM[0] + f * (FAR_EXTRA_RPM[1] - FAR_EXTRA_RPM[0]);
    }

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

    /** The speed for a shot from this far with a hood that does not move, rpm, in steps of 10. NaN, or further than any
     *  shot: the default distance. */
    public static double fixedHoodRpmAt(double distanceIn) {
        return Math.round(at(FIXED_HOOD_RPM, distanceIn > FARTHEST_SHOT_IN ? Double.NaN : distanceIn) * RPM_SCALE / 10.0) * 10.0;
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
