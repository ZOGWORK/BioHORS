package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;

/**
 * Every point of the V2 two-tip auto, for RED, in the field frame (inches, radians, origin at the
 * field centre, +X toward BLUE, +Y away from the audience, CCW headings). BLUE is the point mirror,
 * {@link AutoPoses#of}.
 *
 * The V2 robot (16.9 x 13.2 in, MEASURED FROM CAD) aims with its turret, so it never turns just to
 * shoot: it shoots from where the route already is, facing where it goes next. The route:
 *
 * <pre>
 *  start (south wall, behind the hive)  the turret aimed in INIT: volley the 4 preloads into the
 *                                       south cell, straight ahead: tip 1
 *   -> west along the south wall, the robot's side on the wall, sweeping the garden's 4 pollen
 *   -> turn out of the corner to face north, then head on up the lane west of the hive
 *   -> the north spot, already facing flower 1: volley 4 into the north cell (now up)
 *   -> forward into flower 1, square to it and centred, bar down, collect 4
 *   -> back out the same curve to the north spot: volley 4, tip 2
 *   -> down the lane to flower 0 (west wall), centred, collect 4
 *   -> back out and reverse into the start spot: volley 4 into the south cell, straight ahead
 *   -> park in the south-west corner, the garden's (empty by then), a short drive west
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
     *  side 1.25 in off the wall the whole sweep, and the 13.2 in mouth covers the row. SET FROM SIM. */
    public static final double GARDEN_LANE_Y = -WALL_IN + HALF_WIDTH_IN + 1.25;
    /** Where the turn off the start ends: facing west, already down on the wall (1 in above the
     *  lane), well before the first pollen (x -60.6). SET FROM SIM. */
    public static final Pose GARDEN_SWEEP_START = new Pose(-36.0, GARDEN_LANE_Y + 1.0, Math.PI);
    /** Where it ends: the mouth past the last pollen (x -69.27), 1.7 in off the west wall. SET FROM SIM. */
    public static final Pose GARDEN_SWEEP_END = new Pose(-59.0, GARDEN_LANE_Y, Math.PI);
    /** Out of the garden corner: up off the wall while turning from west to north. SET FROM SIM. */
    public static final Pose TURN_OUT_END = new Pose(-52.0, -50.0, Math.PI / 2);

    /** Flower 1 (north wall, x -24) and flower 0 (west wall, y -24): MEASURED FROM CAD (field file). */
    public static final double FLOWER_1_X = -24.0, FLOWER_0_Y = -24.0;
    /** The north spot: 44 in from the north cell, facing flower 1 (the turret, -92 deg, reaches the
     *  cell behind). Clear of the loading zone (x &lt; -59.1). SET FROM SIM. */
    public static final Pose SCORE_NORTH = new Pose(-48.0, 36.0,
            Math.atan2(69.46 - 36.0, FLOWER_1_X + 48.0));
    /** Below flower 1, square to it and centred on it, bar down before driving in. The pickup is V1's
     *  distance from the flower (11.46 in), the same flower mech. */
    public static final Pose FLOWER_APPROACH = new Pose(FLOWER_1_X, 50.0, Math.PI / 2);
    public static final Pose FLOWER_PICKUP = new Pose(FLOWER_1_X, 58.0, Math.PI / 2);
    /** Flower 0, the same: square to the west wall and centred on the flower. */
    public static final Pose WEST_FLOWER_APPROACH = new Pose(-46.0, FLOWER_0_Y, Math.PI);
    public static final Pose WEST_FLOWER_PICKUP = new Pose(-58.0, FLOWER_0_Y, Math.PI);
    /** The south spot: the preload spot, 1.25 in off the wall, facing north, the south cell straight
     *  ahead (the turret near 0) and 53 in out, a shallow shot. SET FROM SIM. */
    public static final Pose SCORE_SOUTH = new Pose(START.x(), -WALL_IN + BACK_IN + 1.25, Math.PI / 2);
    /** Park: the south-west corner (the garden's, empty by then), a straight slide west along the
     *  wall from the south spot, still facing north (turning there, 1.25 in off the wall, swings a
     *  corner into it). SET FROM SIM. */
    public static final Pose PARK = new Pose(-52.0, SCORE_SOUTH.y(), Math.PI / 2);

    // ---- Bezier control points (RED). Each leg's heading is ONE interpolation (tangent or one
    // linear turn), never a string of pieces: a piecewise heading made V1's last leg twitch. ----
    /** Start -> the garden lane: straight up off the wall first (a turn with the back 0.25 in off
     *  the wall swings its corners into it), then west, turning from north to west. SET FROM SIM. */
    public static final Pose[] TO_GARDEN = {new Pose(-13.0, -50.0), new Pose(-26.0, GARDEN_LANE_Y + 1.0)};
    /** Out of the turn -> the north spot, forward: due north up the lane west of the hive (x about
     *  -51, clear of the hive frame), bending to arrive facing flower 1. SET FROM SIM. */
    public static final Pose[] TO_NORTH = {new Pose(-52.0, -20.0), new Pose(-53.0, 29.0)};
    /** The north spot -> flower 1's approach, forward: leaves the way the robot faces, arrives
     *  facing north. Driven backward the same way to come back. SET FROM SIM. */
    public static final Pose[] TO_FLOWER = {new Pose(-43.0, 43.0), new Pose(FLOWER_1_X, 44.0)};
    /** The north spot -> flower 0's approach, down the lane, turning to face west. SET FROM SIM. */
    public static final Pose[] TO_WEST_FLOWER = {new Pose(-52.0, 10.0), new Pose(-34.0, FLOWER_0_Y)};
    /** Flower 0 -> the south spot, backing out: east off the wall, then down onto the spot. SET FROM SIM. */
    public static final Pose[] TO_SOUTH_SPOT = {new Pose(-40.0, FLOWER_0_Y), new Pose(START.x(), -46.0)};
}
