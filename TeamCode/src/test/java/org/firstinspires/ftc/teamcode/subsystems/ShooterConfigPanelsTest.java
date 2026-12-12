package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.jupiter.api.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Panels' Configurables skip final fields (seen on the robot, 2026-12-12), so the shooter configs
 * must stay public static non-final, with public non-final gains inside, to be tuned live.
 */
class ShooterConfigPanelsTest {
    @Test
    void shooterConfigsAreListedByPanels() throws Exception {
        for (String name : new String[] {"POLLEN_SHOOTER", "NECTAR_SHOOTER", "V2_SHOOTER"}) {
            int m = MechanismConstants.class.getField(name).getModifiers();
            assertTrue(Modifier.isPublic(m) && Modifier.isStatic(m), name + " is public static");
            assertFalse(Modifier.isFinal(m), name + " must not be final: Panels would not list it");
        }
        for (String gain : new String[] {"kP", "kI", "kD", "kF", "kS", "targetRpm"}) {
            Field f = ShooterController.Config.class.getField(gain);
            assertFalse(Modifier.isFinal(f.getModifiers()) || Modifier.isStatic(f.getModifiers()),
                    "Config." + gain + " must be a public non-final instance field");
        }
    }
}
