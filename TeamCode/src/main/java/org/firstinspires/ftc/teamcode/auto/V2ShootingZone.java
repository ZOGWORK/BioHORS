package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * Where the V2 robot may shoot into a hive cell from: on its own half, outboard of the cell's outer
 * face (BIOBUZZ: a pollen scores only from that cell's floor quarter), at a distance the auto's
 * shot is set for, and with the cell inside the turret's reach. The V2 auto opens the gate only
 * here, wherever the robot is facing.
 */
@Configurable
public final class V2ShootingZone {

    /** SPEC (BIOBUZZ manual Fig 9-10, the field file): a cell's outer face, inches from the pivot in y. */
    public static final double CELL_OUTER_FACE_IN = 18.58;
    /** Distance from the cell's centre the auto's shot is set for, inches. SET FROM SIM: V1's spots
     *  were 48-54 in out (ShotSweepTest); the V2 route shoots from 47 and 54. */
    public static double MIN_RANGE_IN = 40.0, MAX_RANGE_IN = 58.0;
    /** Kept back from the cell's outer face and the centre line, inches. SET BY HAND. */
    public static double MARGIN_IN = 3.0;

    private V2ShootingZone() {
    }

    /** True when a robot at pose (field frame) may shoot into this alliance's cell. */
    public static boolean inZone(Alliance alliance, FieldTargets.Cell cell, Pose pose) {
        if (pose == null) return false;
        double[] c = FieldTargets.cellAimPoint(alliance, cell);
        double hiveX = FieldTargets.hiveX(alliance);
        boolean ownHalf = alliance == Alliance.RED ? pose.x() < -MARGIN_IN : pose.x() > MARGIN_IN;
        boolean north = c[1] > 0;
        boolean outboard = north ? pose.y() > CELL_OUTER_FACE_IN + MARGIN_IN : pose.y() < -CELL_OUTER_FACE_IN - MARGIN_IN;
        double range = Math.hypot(c[0] - pose.x(), c[1] - pose.y());
        double turretDeg = TurretController.angleToTargetDeg(pose.x(), pose.y(), pose.heading(), c[0], c[1]);
        boolean reachable = turretDeg >= V2Constants.TURRET_MIN_DEG && turretDeg <= V2Constants.TURRET_MAX_DEG;
        return ownHalf && outboard && range >= MIN_RANGE_IN && range <= MAX_RANGE_IN && reachable && hiveX != 0;
    }

    /** True in the zone for either cell (the match checks a launch against wherever the robot is). */
    public static boolean inAnyZone(Alliance alliance, Pose pose) {
        return inZone(alliance, FieldTargets.Cell.NORTH, pose) || inZone(alliance, FieldTargets.Cell.SOUTH, pose);
    }
}
