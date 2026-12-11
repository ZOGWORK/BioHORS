package org.firstinspires.ftc.teamcode.sim;
import org.firstinspires.ftc.teamcode.tuning.PollenLoadTuner;
/** Keep the bench CSV in the test output folder without changing the real OpMode logic. */
public class ConfiguredPollenLoadTuner extends PollenLoadTuner {
    @Override public void runOpMode() {
        String saved = OUTPUT_DIR;
        try { OUTPUT_DIR = (String) blackboard.get("pollen.testDir"); super.runOpMode(); }
        finally { OUTPUT_DIR = saved; }
    }
}
