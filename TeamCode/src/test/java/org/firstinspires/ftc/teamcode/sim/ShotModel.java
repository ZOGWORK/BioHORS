package org.firstinspires.ftc.teamcode.sim;

/**
 * Where and how fast a launched ball leaves the robot, from the robot's CAD (docs/ROBOT_CAD.md).
 *
 * Each shooter pinches the ball between its flywheel (above) and a fixed ramp (below), so the ball
 * rolls out along the ramp's top edge. A ball rolling between a moving rim and a fixed surface moves
 * at about half the rim speed; GRIP_EFFICIENCY is that fraction (PLACEHOLDER: real slip, ball
 * squish and the flywheel's speed dip per shot all lower it; measure it by filming a shot).
 *
 * Robot frame: forward, left, up from the floor, about the drive centre.
 */
public final class ShotModel {

    // MEASURED FROM CAD: the 72 mm Rhino wheel, 1:1 on the motor (team-confirmed).
    public static final double WHEEL_RADIUS_IN = 72.0 / 25.4 / 2.0;
    // PLACEHOLDER (physics of a ball rolling on a fixed hood: half the rim speed). NEEDS MEASUREMENT.
    public static double GRIP_EFFICIENCY = 0.5;
    /** The V2 shooter's grip, used by the V2 physics tests. CALIBRATED FROM ROBOT (the team,
     *  2026-12-13): the team set the auto to 3150 rpm on the robot (3120 left the last pollen short),
     *  so 3150 rpm is given the 210 in/s that scored from all three auto spots in sim (2830 rpm
     *  at the PLACEHOLDER 0.5). Was 3120, and 3000 (2026-12-12). A range on the robot, not a filmed shot:
     *  NEEDS MEASUREMENT still. */
    public static final double V2_GRIP_EFFICIENCY = 0.5 * 2830.0 / 3150.0;

    /** A V2 ball's exit speed, in/s, at this flywheel rpm (V2_GRIP_EFFICIENCY). */
    public static double v2ExitSpeed(double rpm) {
        return rpm * 2.0 * Math.PI / 60.0 * WHEEL_RADIUS_IN * V2_GRIP_EFFICIENCY;
    }

    // Pollen (right side). MEASURED FROM CAD: the top edge of the PS ramp (CAD x 2.56, z 9.6) plus
    // the ball's 1.4 in radius; the flywheel's centre plane 2.9 in right of the drive centre.
    public static final double POLLEN_FORWARD_IN = -0.9;
    public static final double POLLEN_LEFT_IN = -2.9;
    public static final double POLLEN_UP_IN = 12.1;
    // MEASURED FROM CAD (the team's Onshape side-plate sketch, 2026-10-30): the pollen hood's face
    // leans 15 deg back from vertical, so the ball leaves 90 - 15 = 75 deg above the floor. (An earlier
    // reading of 44 deg was the slope of the ramp's top edge, not the hood the ball leaves along.)
    public static final double POLLEN_PITCH_MEASURED_DEG = 75.0;
    /** The angle a launch uses; tests may set it for a what-if sweep and must put it back. */
    public static double POLLEN_PITCH_DEG = POLLEN_PITCH_MEASURED_DEG;

    // Nectar (left side). MEASURED FROM CAD: the nectar hood's top edge (CAD x 2.3, z 9.4).
    public static final double NECTAR_FORWARD_IN = -0.6;
    public static final double NECTAR_LEFT_IN = 2.6;
    public static final double NECTAR_UP_IN = 11.9;
    public static double NECTAR_PITCH_DEG = 49.0;

    // The adjustable-hood shooter ("Main Zeke V3.step", 2026-12-24). MEASURED FROM CAD: the 72 mm
    // wheel's axle is 15.09 mm behind the turret pivot and 287.37 mm above the floor. The hood swings
    // about that axle, its face 105.27 mm out (1.85 mm of compression on a 71.12 mm pollen), so the gap
    // is the same at every angle. The ball rides up the wheel's FRONT, between wheel and hood, and
    // leaves where the hood ends: hood deg below level, moving hood deg forward of straight up.
    public static final double ADJ_AXLE_FORWARD_IN = -15.09 / 25.4, ADJ_AXLE_UP_IN = 287.37 / 25.4;
    /** The ball's centre from the axle: midway between the wheel (36 mm) and the hood (105.27 mm). */
    public static final double ADJ_BALL_RADIUS_IN = (36.0 + 105.27) / 2.0 / 25.4;

    /** Where the ball's centre leaves the adjustable hood: {forward of the turret pivot, up}, inches.
     *  APPROX: it leaves exactly at the hood's end. */
    public static double[] adjustableExit(double hoodDeg) {
        double h = Math.toRadians(hoodDeg);
        return new double[] {ADJ_AXLE_FORWARD_IN + ADJ_BALL_RADIUS_IN * Math.cos(h),
                ADJ_AXLE_UP_IN - ADJ_BALL_RADIUS_IN * Math.sin(h)};
    }

    private ShotModel() {
    }

    /** Ball exit speed, in/s, for a flywheel at the given rpm. */
    public static double exitSpeed(double rpm) {
        return rpm * 2.0 * Math.PI / 60.0 * WHEEL_RADIUS_IN * GRIP_EFFICIENCY;
    }

    /**
     * Field position {x, y, z} and velocity {vx, vy, vz} of a pollen leaving a robot at (x, y, h)
     * with the pollen flywheel at rpm (the robot's own motion is added in).
     */
    public static double[] pollenLaunch(double x, double y, double h, double rpm, double robotVx, double robotVy) {
        return launch(x, y, h, rpm, POLLEN_FORWARD_IN, POLLEN_LEFT_IN, POLLEN_UP_IN, POLLEN_PITCH_DEG,
                robotVx, robotVy);
    }

    static double[] launch(double x, double y, double h, double rpm, double fwd, double left, double up,
                           double pitchDeg, double robotVx, double robotVy) {
        double c = Math.cos(h), s = Math.sin(h);
        double v = exitSpeed(rpm), p = Math.toRadians(pitchDeg);
        return new double[] {
                x + fwd * c - left * s, y + fwd * s + left * c, up,
                v * Math.cos(p) * c + robotVx, v * Math.cos(p) * s + robotVy, v * Math.sin(p)};
    }
}
