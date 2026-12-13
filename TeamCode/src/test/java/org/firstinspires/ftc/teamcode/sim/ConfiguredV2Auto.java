package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.auto.TwoTipV2Auto;
import org.firstinspires.ftc.teamcode.teleop.GatedFeeder;

/**
 * The V2 auto, unchanged, with GatedFeeder.AUTO_ENABLED set from OpMode.blackboard first (like
 * ConfiguredV2TeleOp: the sim-clock class loader has its own copy of GatedFeeder), then put back.
 */
public final class ConfiguredV2Auto extends TwoTipV2Auto {

    /** GatedFeeder.AUTO_ENABLED for this run (off on the robot). */
    static final String GATED_FEED = "sim.v2.autoGatedFeed";

    @Override
    public void runOpMode() {
        boolean saved = GatedFeeder.AUTO_ENABLED;
        try {
            if (blackboard.containsKey(GATED_FEED)) GatedFeeder.AUTO_ENABLED = (Boolean) blackboard.get(GATED_FEED);
            super.runOpMode();
        } finally {
            GatedFeeder.AUTO_ENABLED = saved;
        }
    }
}
