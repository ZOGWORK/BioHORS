package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * The hood as designed, for one run: meshed at 0.5 and lifting closer in, which is how BioHorsV2Sim's hood is
 * built. The robot's own hood stays at one position (V2Constants.HOOD_POS_AT_*, the team, 2026-12-30) whose real
 * angle nobody has measured, so no sim can say whether its shots go in. These runs check everything else.
 * Used inside the OpMode's class loader, which has its own V2Constants.
 */
final class DesignedHood {

    static final double LOWEST = 0.5, STEEPEST = 0.5 - 10.0 / 300.0;

    /** Sets it; run the result to put the robot's own back. */
    static Runnable set() {
        double at25 = V2Constants.HOOD_POS_AT_25, at15 = V2Constants.HOOD_POS_AT_15;
        V2Constants.HOOD_POS_AT_25 = LOWEST;
        V2Constants.HOOD_POS_AT_15 = STEEPEST;
        return () -> {
            V2Constants.HOOD_POS_AT_25 = at25;
            V2Constants.HOOD_POS_AT_15 = at15;
        };
    }

    private DesignedHood() {
    }
}
