package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;

/**
 * Every point of the V2 two-tip auto, for RED, in the field frame (inches, radians, origin at the
 * field centre, +X toward BLUE, +Y away from the audience, CCW headings). BLUE is the point mirror,
 * {@link AutoPoses#of}.
 *
 * The V2 robot (16.9 x 13.2 in, MEASURED FROM CAD) aims with its turret, so it never turns to face
 * the hive: it shoots from where the route already is. The route:
 *
 * <pre>
 *  start (south wall, behind the hive)  volley the 4 preloads into the south cell: tip 1
 *   -> west along the south wall, sweeping the garden's 4 pollen into the intake
 *   -> north up the lane west of the hive (clear of the middle and the hive frame)
 *   -> the north spot: volley 4 into the north cell (now up)
 *   -> flower 1 (north wall), bar down, collect 4 -> back to the north spot: volley 4, tip 2
 *   -> forward down the west lane to flower 0 (west wall), collect 4
 *   -> the south spot: volley 4 into the south cell (up again after tip 2)
 *   -> park by the north-west corner
 * </pre>
 *
 * A turret pointing more than TURRET_MAX_DEG off the chassis cannot shoot, so each spot's heading
 * keeps the hive within the turret's reach (V2AutoPosesTest checks every spot, RED and BLUE).
 */
public final class V2AutoPoses {

    private V2AutoPoses() {
    }

    // ---- V2 geometry, MEASURED FROM CAD ("Main Brobot.step", 2026-12-03) ----
    /** Drive centre to the frame's back face and to its sides, inches. */
    public static final double BACK_IN = 7.02, HALF_WIDTH_IN = 6.61;
    private static final double WALL_IN = 70.674;   // MEASURED FROM CAD (field file)

    // ---- the route (RED) ----
    /** Back to the south wall (0.25 in off it), behind the hive, facing north. SET FROM SIM. */
    public static final Pose START = new Pose(-13.0, -WALL_IN + BACK_IN + 0.25, Math.PI / 2);
    /** The preloads are shot from the start: 54 in from the south cell, inside its floor quarter. */
    public static final Pose SCORE_PRELOAD = START;

    /** The garden row is 1.4 in off the south wall (y -69.27): the robot faces west with its left
     *  side 1.25 in off the wall (the lane leg turns up from here), and the 13.2 in mouth still covers the row. SET FROM SIM. */
    public static final double GARDEN_LANE_Y = -WALL_IN + HALF_WIDTH_IN + 1.25;
    /** Where the turn off the start ends: facing west, 5 in above the lane, so no corner nears the
     *  wall while the robot turns. The sweep slides down onto the lane from here. SET FROM SIM. */
    public static final Pose GARDEN_SWEEP_START = new Pose(-40.0, GARDEN_LANE_Y + 5.0, Math.PI);
    /** Where it ends: the mouth past the last pollen (x -69.27), 1.7 in off the west wall. SET FROM SIM. */
    public static final Pose GARDEN_SWEEP_END = new Pose(-59.0, GARDEN_LANE_Y, Math.PI);

    /** The north spot: 47 in from the north cell, facing west so the turret (108 deg) reaches it. SET FROM SIM. */
    public static final Pose SCORE_NORTH = new Pose(-26.0, 50.0, Math.PI);
    /** Below flower 1, facing it, bar down before driving in (V1's approach and pickup, the same flower mech). */
    public static final Pose FLOWER_APPROACH = new Pose(-21.0, 46.0, Math.PI / 2);
    public static final Pose FLOWER_PICKUP = new Pose(-21.0, 58.0, Math.PI / 2);
    /** Flower 0 (west wall, y -24): the north flower's approach and pickup turned a quarter turn,
     *  the same flower and the same mech. Facing west into it. */
    public static final Pose WEST_FLOWER_APPROACH = new Pose(-46.0, -21.0, Math.PI);
    public static final Pose WEST_FLOWER_PICKUP = new Pose(-58.0, -21.0, Math.PI);
    /** The south spot for flower 0's pollen: 46 in from the south cell, facing south-west so the
     *  turret (-99 deg) reaches it. SET FROM SIM. */
    public static final Pose SCORE_SOUTH = new Pose(-50.0, -36.0, 3 * Math.PI / 4);
    /** Park: by the north-west corner, out of the lanes (V1's park spot). */
    public static final Pose PARK = new Pose(-61.5, 49.0, 0.0);

    // ---- Bezier control points (RED). Each leg's heading is ONE interpolation (tangent or one
    // linear turn), never a string of pieces: a piecewise heading made V1's last leg twitch. ----
    /** Start -> the garden lane: straight up off the wall first (a turn with the back 0.25 in off
     *  the wall swings its corners into it), then west, turning from north to west. SET FROM SIM. */
    public static final Pose[] TO_GARDEN = {new Pose(-13.0, -50.0), new Pose(-26.0, GARDEN_LANE_Y + 5.0)};
    /** Garden -> the north spot: up the lane west of the hive (x about -42), well clear of the hive
     *  frame's west bar (x -24.8) and the middle of the field. The first control point is due east of
     *  the sweep's end, so the reversed tangent starts at exactly west: no twist by the corner. */
    public static final Pose[] TO_NORTH = {new Pose(-42.0, GARDEN_LANE_Y), new Pose(-44.0, 10.0), new Pose(-40.0, 48.0)};
    /** The north spot -> flower 0: forward down the lane west of the hive. The first control point
     *  is due west of the north spot (the robot faces west there), the last due east of the
     *  approach, so the tangent heading starts and ends where the robot already points. SET FROM SIM. */
    public static final Pose[] TO_WEST_FLOWER = {new Pose(-42.0, 50.0), new Pose(-46.0, 10.0), new Pose(-28.0, -21.0)};
    /** The north spot -> the park, along the north side. */
    public static final Pose[] TO_PARK = {new Pose(-40.0, 56.0)};
}
