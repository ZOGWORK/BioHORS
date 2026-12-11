package org.firstinspires.ftc.teamcode.tuning;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;
class PollenLoadSamplesTest {
    @Test void computesMeasuredMeansAndRejectsMissingSensors() {
        PollenLoadSamples s = new PollenLoadSamples();
        assertTrue(s.add(12, 1, 2, 100, 200));
        assertTrue(s.add(10, 3, 4, 80, 100));
        assertFalse(s.add(Double.NaN, 1, 2, 3, 4));
        assertFalse(s.add(12, -1, 2, 3, 4));
        assertEquals(2, s.count());
        assertEquals(11, s.mean(0)); assertEquals(2, s.mean(1));
        assertEquals(3, s.mean(2)); assertEquals(90, s.mean(3)); assertEquals(150, s.mean(4));
        assertTrue(s.ranges().contains("1.00..3.00A"));
    }
}
