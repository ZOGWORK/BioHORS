package org.firstinspires.ftc.teamcode.panels;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;

import org.firstinspires.ftc.teamcode.aim.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/** Panels page: the servos to measure or nudge on the robot. See {@link PanelsPages}. */
@Configurable
public final class TurretHoodFlower {

    private TurretHoodFlower() {
    }

    /** The turret servo's real travel from position 0 to 1, degrees. */
    @Sorter(sort = 1) public static double turretServoTravelDeg = V2Constants.SERVO_RANGE_DEG;
    /** The turret's limits, degrees from forward, left positive. */
    @Sorter(sort = 2) public static double turretRightLimitDeg = V2Constants.TURRET_MIN_DEG;
    @Sorter(sort = 3) public static double turretLeftLimitDeg = V2Constants.TURRET_MAX_DEG;
    /** The hood servo's position at each end of the hood. */
    @Sorter(sort = 4) public static double hoodPositionAt15Deg = V2Constants.HOOD_POS_AT_15;
    @Sorter(sort = 5) public static double hoodPositionAt25Deg = V2Constants.HOOD_POS_AT_25;
    /** All of the shot table's speeds times this. */
    @Sorter(sort = 6) public static double shotTableSpeedScale = ShotTable.RPM_SCALE;
    @Sorter(sort = 7) public static double flowerBarDown = V2Constants.FLOWER_BAR_DOWN;
    @Sorter(sort = 8) public static double flowerBarStowed = V2Constants.FLOWER_BAR_STOWED;
    /** The turret's motion profile: top speed deg/s, and how hard it speeds up and slows down, deg/s^2. */
    @Sorter(sort = 9) public static double turretMaxSpeed = V2Constants.TURRET_MAX_SPEED_DEG_PER_S;
    @Sorter(sort = 10) public static double turretMaxAccel = V2Constants.TURRET_MAX_ACCEL_DEG_PER_S2;
}
