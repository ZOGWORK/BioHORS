package org.firstinspires.ftc.teamcode.panels;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.teleop.VolleySequence;

/** Panels page: a volley, from the feed to the last pollen's extra speed. See {@link PanelsPages}. */
@Configurable
public final class Shots {

    private Shots() {
    }

    /** Extra rpm for each pollen of a volley after the first, and where it stops. */
    @Sorter(sort = 1) public static double boostRpmPerShot = VolleySequence.BOOST_RPM_PER_SHOT;
    @Sorter(sort = 2) public static double boostMaxRpm = VolleySequence.BOOST_MAX_RPM;
    /** Seconds between pollen. */
    @Sorter(sort = 3) public static double boostSpacingS = VolleySequence.BOOST_SHOT_SPACING_S;
    /** How long a teleop volley feeds, seconds. */
    @Sorter(sort = 4) public static double fireSeconds = VolleySequence.FIRE_WINDOW_S;
    @Sorter(sort = 5) public static double intakeFeedPower = V2Constants.INTAKE_FEED_POWER;
    @Sorter(sort = 6) public static double transferFeedPower = V2Constants.TRANSFER_FEED_POWER;
    /** The gate servo's open position, 0 to 1. */
    @Sorter(sort = 7) public static double gateOpen = V2Constants.GATE_OPEN;
    /** The autos' shooting speed, and teleop's speed with no pollen aboard, rpm. */
    @Sorter(sort = 8) public static double autoRpm = V2Constants.AUTO_SHOOTER_RPM;
    @Sorter(sort = 9) public static double idleRpm = V2Constants.SHOOTER_IDLE_RPM;
    /** The gate servo's shut position. Higher = closes less. */
    @Sorter(sort = 10) public static double gateClosed = V2Constants.GATE_CLOSED;
}
