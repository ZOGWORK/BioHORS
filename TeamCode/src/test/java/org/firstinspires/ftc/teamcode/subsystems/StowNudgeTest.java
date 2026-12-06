package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class StowNudgeTest {

    @Test
    void eachPressMovesOneStepAndHoldingDoesNotRepeat() {
        StowNudge n = new StowNudge(0.01, false, false);
        double p = 0.90;
        p = n.update(p, true, false);    // press back
        assertEquals(0.91, p, 1e-9, "a press of back adds a step");
        p = n.update(p, true, false);    // still held
        p = n.update(p, true, false);
        assertEquals(0.91, p, 1e-9, "holding it does not repeat");
        p = n.update(p, false, false);
        p = n.update(p, true, false);    // second press
        assertEquals(0.92, p, 1e-9, "a second press adds another");
        p = n.update(p, false, true);    // press forward
        assertEquals(0.91, p, 1e-9, "forward takes a step away");
    }

    @Test
    void aButtonHeldWhenItStartsDoesNotCount() {
        StowNudge n = new StowNudge(0.01, true, false);
        assertEquals(0.90, n.update(0.90, true, false), 1e-9, "held from the start: no press yet");
        n.update(0.90, false, false);
        assertEquals(0.91, n.update(0.90, true, false), 1e-9, "released and pressed: one step");
    }

    @Test
    void itStaysInsideTheServosRange() {
        StowNudge n = new StowNudge(0.01, false, false);
        assertEquals(1.0, n.update(0.995, true, false), 1e-9, "never past 1.0");
        n.update(0.0, false, false);
        assertEquals(0.0, n.update(0.004, false, true), 1e-9, "never below 0.0");
    }
}
