package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;

import org.firstinspires.ftc.teamcode.subsystems.ShooterController;
import org.junit.jupiter.api.Test;

/** The Shooter Tuner works on a copy of a shooter's Config: the copy must carry every field. */
class ShooterTunerCopyTest {

    @Test
    void theTunersCopyCarriesEveryConfigField() throws Exception {
        ShooterController.Config c = new ShooterController.Config();
        int n = 0;
        for (Field f : ShooterController.Config.class.getFields()) {
            if (Modifier.isStatic(f.getModifiers())) continue;
            n++;
            // A value unlike the default for every field, so a field left out shows up.
            if (f.getType() == double.class) f.setDouble(c, 1.25 + n);
            else if (f.getType() == boolean.class) f.setBoolean(c, true);
            else if (f.getType() == String.class) f.set(c, "copy-test-" + n);
            else if (f.getType() == double[].class) f.set(c, new double[] {n, n + 0.5});
            else throw new AssertionError("a Config field of a type this test does not set: " + f);
        }
        Method copy = ShooterTuner.class.getDeclaredMethod("copy", ShooterController.Config.class);
        copy.setAccessible(true);
        ShooterController.Config d = (ShooterController.Config) copy.invoke(null, c);
        for (Field f : ShooterController.Config.class.getFields()) {
            if (Modifier.isStatic(f.getModifiers())) continue;
            if (f.getType() == double[].class) {
                assertArrayEquals((double[]) f.get(c), (double[]) f.get(d), "ShooterTuner.copy carries Config." + f.getName());
            } else {
                assertEquals(f.get(c), f.get(d), "ShooterTuner.copy carries Config." + f.getName());
            }
        }
    }
}
