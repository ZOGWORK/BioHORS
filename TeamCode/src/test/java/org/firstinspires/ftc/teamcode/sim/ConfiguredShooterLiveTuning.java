package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.panels.Shooter;
import org.firstinspires.ftc.teamcode.tuning.ShooterLiveTuning;

import java.util.function.BiConsumer;

/** ShooterLiveTuning, unchanged, with a way for the test to type into its Shooter page: the OpMode runs
 *  in its own class loader, so the test's copy of the page is another one. */
public final class ConfiguredShooterLiveTuning extends ShooterLiveTuning {

    static final String CLASS = "org.firstinspires.ftc.teamcode.sim.ConfiguredShooterLiveTuning";
    /** Put here at the start: (field name, value) typed into Panels' Shooter page. */
    static final String TYPE = "sim.v2.typeIntoShooterPage";

    static final BiConsumer<String, Object> TYPING = (field, value) -> {
        try {
            Shooter.class.getField(field).set(null, value);
        } catch (ReflectiveOperationException e) {
            throw new IllegalArgumentException(field, e);
        }
    };

    @Override
    public void runOpMode() {
        blackboard.put(TYPE, TYPING);
        try {
            super.runOpMode();
        } finally {
            blackboard.remove(TYPE);
        }
    }
}
