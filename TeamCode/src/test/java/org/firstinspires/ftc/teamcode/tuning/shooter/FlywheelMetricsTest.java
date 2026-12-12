package org.firstinspires.ftc.teamcode.tuning.shooter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class FlywheelMetricsTest {

    @Test
    void holdStatistics() {
        double[] rpm = {3090, 3110, 3090, 3110, 3200};
        FlywheelMetrics.Hold h = FlywheelMetrics.hold(rpm, 0, 4, 3100, 15);
        assertEquals(0.0, h.meanErrorRpm, 1e-9);
        assertEquals(10.0, h.stdRpm, 1e-9);
        assertEquals(20.0, h.peakToPeakRpm, 1e-9);
        assertEquals(1.0, h.inWindow, 1e-9);
        assertEquals(0.8, FlywheelMetrics.hold(rpm, 0, 5, 3100, 15).inWindow, 1e-9, "3200 is out");
    }

    @Test
    void stepRiseOvershootSettleAndSaturation() {
        double[] t = {0.0, 0.1, 0.2, 0.3, 0.4, 0.5};
        double[] rpm = {500, 2000, 3080, 3180, 3120, 3100};
        double[] power = {1, 1, 0.5, 0.2, 0.6, 0.7};
        FlywheelMetrics.Step s = FlywheelMetrics.step(t, rpm, power, 0, 6, 3100, 50);
        assertEquals(0.2, s.riseS, 1e-9, "first inside +-50 at 0.2 s");
        assertEquals(80.0, s.overshootRpm, 1e-9);
        assertEquals(0.4, s.settleS, 1e-9, "out at 0.3 s (3180), in for good from 0.4 s");
        assertEquals(2.0 / 6.0, s.saturated, 1e-9);
    }

    @Test
    void recoveryAndOscillation() {
        double[] t = {0.0, 0.1, 0.2, 0.3, 0.4};
        double[] rpm = {2900, 3000, 3080, 3100, 3100};
        assertEquals(0.2, FlywheelMetrics.recoveryS(t, rpm, 0, 5, 3100, 50), 1e-9);
        assertTrue(Double.isNaN(FlywheelMetrics.recoveryS(t, new double[] {2900, 2900, 2900, 2900, 2900}, 0, 5, 3100, 50)));
        double[] ring = {3200, 3000, 3200, 3000, 3200, 3000};
        assertTrue(FlywheelMetrics.oscillating(ring, 0, 6, 3100, 50, 4), "5 swings past +-50");
        assertFalse(FlywheelMetrics.oscillating(new double[] {3120, 3080, 3120, 3080, 3120, 3080}, 0, 6, 3100, 50, 4),
                "inside +-50 is noise, not oscillation");
    }
}
