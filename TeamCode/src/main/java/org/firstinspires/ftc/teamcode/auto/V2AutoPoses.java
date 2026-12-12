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
 *   -> lined up square in front of flower 1: volley 4 into the north cell (now up), the turret
 *      turned about 165 deg to the cell behind
 *   -> bar down, straight in to flower 1, collect 4, straight back out to the same spot and
 *      volley them from there: tip 2 (one spot for both, so one flywheel speed and hood)
 *   -> down the lane to flower 0 (west wall), centred, collect 4
 *   -> back out and reverse into the start spot: volley 4 into the south cell, straight ahead
 *   -> up the lane west of the hive, bar stowed, turning to face east (toward the hive), to park
 *      with the back just inside the south end of the loading zone (west wall)
 *
 * The flower bar is down only from each flower's line-up spot to the volley there; every crossing
 * of the field is made with it stowed.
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
    /** How far above the garden lane the turn into it stays, inches. SET FROM SIM (2026-12-06). */
    public static final double GARDEN_TURN_CLEARANCE_IN = 3.0;
    /** Where the turn off the start ends: facing west, 3 in above the lane, well before the first
     *  pollen (x -60.6); the sweep then closes onto the lane. SET FROM SIM (2026-12-06: was 1 in
     *  above; with the measured Foresight tuning the turn finished later and a corner touched the
     *  south wall at x -30.8). */
    public static final Pose GARDEN_SWEEP_START = new Pose(-36.0, GARDEN_LANE_Y + GARDEN_TURN_CLEARANCE_IN, Math.PI);
    /** The garden wall ride: the sweep is aimed this far PAST the south wall face (the robot's left
     *  side), so the robot closes onto the wall, is pressed flat against it and slides along it: the
     *  wall squares it up and takes out the sideways error. SET BY HAND (the team, 2026-12-12: "make
     *  it hit the wall to move in and then go"; 2 in closer than the old lane's 1.25 in gap). */
    public static final double GARDEN_WALL_PRESS_IN = 0.75;
    /** Where it ends: the mouth past the last pollen (x -69.27), 1.7 in off the west wall (SET FROM SIM),
     *  aimed GARDEN_WALL_PRESS_IN into the south wall; the sweep ends on progress, not on arrival. */
    public static final Pose GARDEN_SWEEP_END = new Pose(-59.0, -WALL_IN + HALF_WIDTH_IN - GARDEN_WALL_PRESS_IN, Math.PI);
    /** Out of the garden corner: up off the wall while turning from west to north. SET FROM SIM. */
    public static final Pose TURN_OUT_END = new Pose(-52.0, -50.0, Math.PI / 2);

    /** Flower 1 (north wall, x -24) and flower 0 (west wall, y -24): MEASURED FROM CAD (field file). */
    public static final double FLOWER_1_X = -24.0, FLOWER_0_Y = -24.0;
    /** The north spot: lined up square in front of flower 1 and centred on it, 41 in from the north
     *  cell, which is behind the robot: the turret turns about -165 deg (its travel reaches -190,
     *  V2Constants). 9 in short of the pickup, so the robot arrives with the bar still up and drops
     *  it here before driving in; the bar tip, once down, stops 4 in short of the flower. SET FROM SIM. */
    public static final Pose SCORE_NORTH = new Pose(FLOWER_1_X, 49.0, Math.PI / 2);
    /** The bar goes down here, then the robot drives straight in. */
    public static final Pose FLOWER_APPROACH = SCORE_NORTH;
    /** In the flower: V1's distance from it (11.46 in), the same flower mech. Back at y 58 (the team,
     *  2026-12-12: only the second flower collect moves closer; #125 had it at 60.5). No volley from
     *  here: the robot backs out to SCORE_NORTH to fire tip 2. */
    public static final Pose FLOWER_PICKUP = new Pose(FLOWER_1_X, 58.0, Math.PI / 2);
    /** Flower 0, the same: square to the west wall and centred on the flower. */
    public static final Pose WEST_FLOWER_APPROACH = new Pose(-46.0, FLOWER_0_Y, Math.PI);
    /** The second flower collect, 4.5 in deeper than V1's -58: SET BY HAND (the team, 2026-12-12: 2.5 in
     *  in #125, then "just move in 2 more inches for the flower"). The frame front would reach x -72.39,
     *  1.7 in past the west wall face: the robot presses in until the bar or frame meets the wall,
     *  and COLLECT_FLOWER_TIMEOUT_S ends the leg. */
    public static final Pose WEST_FLOWER_PICKUP = new Pose(-62.5, FLOWER_0_Y, Math.PI);
    /** The south spot: the preload spot, 1.25 in off the wall, facing north, the south cell straight
     *  ahead (the turret near 0) and 53 in out, a shallow shot. SET FROM SIM. */
    public static final Pose SCORE_SOUTH = new Pose(START.x(), -WALL_IN + BACK_IN + 1.25, Math.PI / 2);
    /** The alliance's loading zone, the field file's loadingZoneRed (MEASURED FROM CAD). */
    public static final double LOADING_ZONE_MIN_X = -70.674, LOADING_ZONE_MAX_X = -59.101,
            LOADING_ZONE_MIN_Y = 23.907, LOADING_ZONE_MAX_Y = 46.599;
    /** Park: facing east (toward the hive), the back about 3 in inside the south end of the loading
     *  zone, the rest of the robot out on the field. SET BY HAND (the team, 2026-12-03: "just a
     *  little" in, facing the hive, then "rotate right 90" from facing north). */
    public static final Pose PARK = new Pose(LOADING_ZONE_MAX_X - 3.0 + BACK_IN, 34.0, 0.0);
    /** Drive centre to the frame's front face, inches. MEASURED FROM CAD. */
    public static final double FRONT_IN = 9.89;

    // ---- Bezier control points (RED). Each leg's heading is ONE interpolation (tangent or one
    // linear turn), never a string of pieces: a piecewise heading made V1's last leg twitch. ----
    /** Start -> the garden lane: straight up off the wall first (a turn with the back 0.25 in off
     *  the wall swings its corners into it), then west, turning from north to west. SET FROM SIM. */
    public static final Pose[] TO_GARDEN = {new Pose(-13.0, -50.0), new Pose(-26.0, GARDEN_LANE_Y + GARDEN_TURN_CLEARANCE_IN)};
    /** The garden corner -> TURN_OUT_END: east off the west wall along the lane, then bending north,
     *  so it arrives already heading north and TO_NORTH carries on without stopping. SET FROM SIM
     *  (2026-12-08; it was a straight line with a 35 deg kink into TO_NORTH). */
    public static final Pose[] TURN_OUT = {new Pose(-52.0, GARDEN_LANE_Y + 1.0)};
    /** Out of the turn -> the north spot, forward: due north up the lane west of the hive, crossing
     *  east above the hive frame (y &gt; 20) to arrive square to flower 1, facing north. SET FROM SIM. */
    public static final Pose[] TO_NORTH = {new Pose(-52.0, 0.0), new Pose(FLOWER_1_X, 34.0)};
    /** Flower 1 -> flower 0's approach: back out south-west, down the lane west of the hive, turning
     *  from north to west to arrive square to flower 0. SET FROM SIM. */
    public static final Pose[] TO_WEST_FLOWER = {new Pose(-46.0, 46.0), new Pose(-54.0, 0.0), new Pose(-34.0, FLOWER_0_Y)};
    /** The south spot -> the park: north off the wall, west to the lane (x about -52, clear of
     *  flower 0 on the west wall) and up it, turning once, smoothly, from north to facing the hive. SET FROM SIM. */
    public static final Pose[] TO_PARK = {new Pose(-13.0, -48.0), new Pose(-52.0, -44.0), new Pose(-52.0, 4.0),
            new Pose(-54.0, 20.0)};
    /** Flower 0 -> the south spot, backing out: east off the wall, then down onto the spot. SET FROM SIM. */
    public static final Pose[] TO_SOUTH_SPOT = {new Pose(-40.0, FLOWER_0_Y), new Pose(START.x(), -46.0)};
}
