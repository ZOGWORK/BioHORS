package org.firstinspires.ftc.teamcode.panels;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;

import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/** Panels page: things to turn on or off without a new build. See {@link PanelsPages}. */
@Configurable
public final class Switches {

    private Switches() {
    }

    /** On: the transfer slows with 2 pollen aboard and stops with 3. Off: it never stops while collecting. */
    @Sorter(sort = 1) public static boolean transferSaver = V2Constants.TRANSFER_SAVER_ENABLED;
    /** Teleop holds full shooting speed the whole time instead of idling. */
    @Sorter(sort = 2) public static boolean shooterAlwaysFull = V2Constants.SHOOTER_ALWAYS_FULL;
    /** B opens and shuts the gate. The V3 Testing TeleOp always has it. */
    @Sorter(sort = 3) public static boolean gateOnB = V2Constants.GATE_TOGGLE_ON_B;
    /** Hood angle and speed from the distance. Only once both hood positions are measured; read at INIT. */
    @Sorter(sort = 4) public static boolean shotTable = V2Constants.SHOT_TABLE_ENABLED;
    /** On: the turret, hood and flower bar speed up and slow down smoothly. Off: they snap. */
    @Sorter(sort = 5) public static boolean servoProfiles = V2Constants.SERVO_PROFILES_ENABLED;
    /** Teleop: Y does not shoot while the robot faces away from the hive. */
    @Sorter(sort = 7) public static boolean yNeedsHive = V2Constants.Y_NEEDS_HIVE;
    /** Teleop, from 62 in out: Y waits for the wheel after each pollen. */
    @Sorter(sort = 8) public static boolean farShotFeed = V2Constants.FAR_SHOT_FEED;
    /** Teleop: rpm added to what the distance gives, everywhere. + = faster. */
    @Sorter(sort = 9) public static double rpmOffset = V2Constants.TELEOP_RPM_OFFSET;
    @Sorter(sort = 6) public static double aimTowardOpeningIn = FieldTargets.AIM_TOWARD_OPENING_IN;
}
