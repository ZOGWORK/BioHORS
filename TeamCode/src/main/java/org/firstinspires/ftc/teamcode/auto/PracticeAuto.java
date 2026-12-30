package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * The example auto to copy: shoot the 4 preloads, sweep the garden, shoot those 4, park (V2AutoBase
 * does the park). Every point is RED, read off the visualizer: x and y in inches from the field centre,
 * heading in degrees (0 = toward BLUE, 90 = away from the audience, 180 = toward the RED wall).
 */
@Autonomous(name = "🐝 Practice Auto", group = "V2", preselectTeleOp = "🐝 Comp TeleOp")
public class PracticeAuto extends V2AutoBase {

    // ---- 1. The points. SET FROM SIM: the same spots as V2AutoPoses. ----
    static final Pose START = at(-13.0, -63.4, 90);
    static final Pose GARDEN_START = at(-36.0, -59.8, 180);
    static final Pose GARDEN_END = at(-59.0, -62.8, 180);
    static final Pose LANE = at(-52.0, -40.0, 90);
    static final Pose SHOOT_NORTH = at(-24.0, 49.0, 0);

    // ---- 2. Speeds, as a fraction of top speed. SET FROM SIM (TwoTipV2Auto's). ----
    static final double FAST = 0.85, SWEEP = 0.35;

    @Override
    protected Pose startPose() {
        return START;
    }

    // ---- 3. The steps, top to bottom. ----
    @Override
    protected Command routine() {
        return inOrder(
                step("SHOOT_PRELOADS", shoot(4)),
                aimAtOtherCell(),                                   // the hive just tipped

                step("TO_GARDEN", together(
                        drive(FAST, GARDEN_START, xy(-13, -50), xy(-26, -59.8)),
                        when(near(GARDEN_START, 12), intakeOn()))), // part way along the path

                step("SWEEP_GARDEN", drive(SWEEP, GARDEN_END)),
                step("LEAVE_GARDEN", drive(FAST, LANE, xy(-52, -61.8))),
                step("TO_NORTH", drive(FAST, SHOOT_NORTH, xy(-52, 0), xy(-52, 49))),
                step("SHOOT_GARDEN", shoot(4)));
    }

    /** A point with a heading in degrees. */
    static Pose at(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    /** A bend in a path: its heading is not used. */
    static Pose xy(double x, double y) {
        return new Pose(x, y, 0);
    }
}
