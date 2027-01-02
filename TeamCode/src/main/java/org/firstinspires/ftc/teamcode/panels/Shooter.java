package org.firstinspires.ftc.teamcode.panels;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * Panels page: the shooter wheel and its two motors. See {@link PanelsPages} for how a page works. The
 * numbers start as the code's own (MechanismConstants.V2_SHOOTER, V2Constants), where their history is.
 */
@Configurable
public final class Shooter {

    private Shooter() {
    }

    /** For the tuners, and teleop with the shot table off. In teleop use rpmOffset on the Switches page. */
    @Sorter(sort = 1) public static double targetRpm = MechanismConstants.V2_SHOOTER.targetRpm;
    /** Feedforward: 1 = the power the measured top speed says the target needs. Tune this one first. */
    @Sorter(sort = 2) public static double kF = MechanismConstants.V2_SHOOTER.kF;
    @Sorter(sort = 3) public static double kP = MechanismConstants.V2_SHOOTER.kP;
    @Sorter(sort = 4) public static double kD = MechanismConstants.V2_SHOOTER.kD;
    /** Full power while the wheel is more than this many rpm too slow, no power this many too fast. 0 = off. */
    @Sorter(sort = 5) public static double bangBangRpm = MechanismConstants.V2_SHOOTER.bangBangRpm;
    /** Power that only overcomes friction. */
    @Sorter(sort = 6) public static double kS = MechanismConstants.V2_SHOOTER.kS;
    /** Use `shooter2`. The match OpModes read this and the directions at INIT; Shooter Live Tuning live. */
    @Sorter(sort = 7) public static boolean twoMotors = V2Constants.SHOOTER_TWO_MOTORS;
    /** shooter2's power as a fraction of shooter's, 0 to 1. */
    @Sorter(sort = 8) public static double shooter2Power = V2Constants.SHOOTER_2_POWER;
    @Sorter(sort = 9) public static boolean shooterReversed =
            V2Constants.SHOOTER_DIRECTION == DcMotorSimple.Direction.REVERSE;
    @Sorter(sort = 10) public static boolean shooter2Reversed =
            V2Constants.SHOOTER_2_DIRECTION == DcMotorSimple.Direction.REVERSE;
}
