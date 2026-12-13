package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.auto.TwoTipV2Auto;

/**
 * The V2 auto, unchanged, with TwoTipV2Auto.LAST_FLOWER_TIME_NEEDED_S set from OpMode.blackboard
 * first (SimLoop's sim-clock class loader has its own copy of the auto's statics, like
 * ConfiguredV2TeleOp), then put back.
 */
public final class ConfiguredV2Auto extends TwoTipV2Auto {

    /** TwoTipV2Auto.LAST_FLOWER_TIME_NEEDED_S for this run. */
    static final String LAST_FLOWER_TIME_NEEDED = "sim.v2auto.lastFlowerTimeNeededS";

    @Override
    public void runOpMode() {
        double saved = TwoTipV2Auto.LAST_FLOWER_TIME_NEEDED_S;
        try {
            if (blackboard.containsKey(LAST_FLOWER_TIME_NEEDED)) {
                TwoTipV2Auto.LAST_FLOWER_TIME_NEEDED_S = (Double) blackboard.get(LAST_FLOWER_TIME_NEEDED);
            }
            super.runOpMode();
        } finally {
            TwoTipV2Auto.LAST_FLOWER_TIME_NEEDED_S = saved;
        }
    }
}
