package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.auto.TwoTipV2Auto;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * The V2 auto, unchanged, with TwoTipV2Auto.LAST_FLOWER_TIME_NEEDED_S and
 * V2Constants.AUTO_VOLLEY_BOOST set from OpMode.blackboard first (SimLoop's sim-clock class loader has its own copy of the auto's statics, like
 * ConfiguredV2TeleOp), then put back.
 */
public final class ConfiguredV2Auto extends TwoTipV2Auto {

    /** TwoTipV2Auto.LAST_FLOWER_TIME_NEEDED_S for this run. */
    static final String LAST_FLOWER_TIME_NEEDED = "sim.v2auto.lastFlowerTimeNeededS";
    /** V2Constants.AUTO_VOLLEY_BOOST for this run (the test's own copy of the static). */
    static final String VOLLEY_BOOST = "sim.v2auto.volleyBoost";

    @Override
    public void runOpMode() {
        double saved = TwoTipV2Auto.LAST_FLOWER_TIME_NEEDED_S;
        Runnable robotsHood = DesignedHood.set();
        boolean savedBoost = V2Constants.AUTO_VOLLEY_BOOST;
        try {
            if (blackboard.containsKey(VOLLEY_BOOST)) {
                V2Constants.AUTO_VOLLEY_BOOST = (Boolean) blackboard.get(VOLLEY_BOOST);
            }
            if (blackboard.containsKey(LAST_FLOWER_TIME_NEEDED)) {
                TwoTipV2Auto.LAST_FLOWER_TIME_NEEDED_S = (Double) blackboard.get(LAST_FLOWER_TIME_NEEDED);
            }
            super.runOpMode();
        } finally {
            robotsHood.run();
            TwoTipV2Auto.LAST_FLOWER_TIME_NEEDED_S = saved;
            V2Constants.AUTO_VOLLEY_BOOST = savedBoost;
        }
    }
}
