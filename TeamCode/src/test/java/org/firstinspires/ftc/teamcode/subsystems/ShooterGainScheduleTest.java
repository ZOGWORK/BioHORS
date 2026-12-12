package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class ShooterGainScheduleTest {
    static final double[] RPM = {500.0, 2500.0};
    static final double[] KP = {0.006, Double.NaN};
    static final double FIXED = 0.02;

    @Test
    void theScheduleInterpolatesByTargetAndNaNMeansThePlainGain() {
        assertEquals(0.006, ShooterController.scheduledGain(RPM, KP, FIXED, 0.0), 1e-12, "held below the first point");
        assertEquals(0.006, ShooterController.scheduledGain(RPM, KP, FIXED, 500.0), 1e-12, "at the first point");
        assertEquals(0.013, ShooterController.scheduledGain(RPM, KP, FIXED, 1500.0), 1e-12, "halfway: halfway to the plain kP");
        assertEquals(FIXED, ShooterController.scheduledGain(RPM, KP, FIXED, 2500.0), 1e-12, "NaN: the plain kP");
        assertEquals(FIXED, ShooterController.scheduledGain(RPM, KP, FIXED, 3150.0), 1e-12, "held above the last point");
        assertEquals(FIXED, ShooterController.scheduledGain(null, KP, FIXED, 500.0), 1e-12, "no schedule: the plain kP");
        assertEquals(FIXED, ShooterController.scheduledGain(RPM, new double[] {0.006}, FIXED, 500.0), 1e-12,
                "a table of the wrong length is ignored");
    }
}
