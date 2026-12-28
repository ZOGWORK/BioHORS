package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.tuning.V2ShooterTuner;

/** The V2 Shooter Tuner, unchanged, with shooter2 switched off. */
public final class ConfiguredV2ShooterTuner extends V2ShooterTuner {

    static final String CLASS = "org.firstinspires.ftc.teamcode.sim.ConfiguredV2ShooterTuner";

    @Override
    public void runOpMode() {
        boolean was = V2Constants.SHOOTER_TWO_MOTORS;
        V2Constants.SHOOTER_TWO_MOTORS = false;
        try {
            super.runOpMode();
        } finally {
            V2Constants.SHOOTER_TWO_MOTORS = was;
        }
    }
}
