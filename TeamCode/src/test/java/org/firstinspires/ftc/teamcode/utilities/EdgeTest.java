package org.firstinspires.ftc.teamcode.utilities;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class EdgeTest {

    @Test
    void roseOnlyOnTheLoopItTurnsOn() {
        Edge e = new Edge(false);
        assertFalse(e.rose(false));
        assertTrue(e.rose(true), "off -> on");
        assertFalse(e.rose(true), "held: not again");
        assertFalse(e.rose(false));
        assertTrue(e.rose(true), "a second press");
    }

    @Test
    void aButtonHeldAtTheStartIsNotAPress() {
        Edge e = new Edge(true);
        assertFalse(e.rose(true), "already held when we began watching");
        assertFalse(e.rose(false));
        assertTrue(e.rose(true), "let go and pressed again");
    }

    @Test
    void fellOnlyOnTheLoopItTurnsOff() {
        Edge e = new Edge(true);
        assertFalse(e.fell(true));
        assertTrue(e.fell(false), "on -> off");
        assertFalse(e.fell(false), "stays off: not again");
    }

    @Test
    void changedEitherWay() {
        Edge e = new Edge(false);
        assertFalse(e.changed(false));
        assertTrue(e.changed(true));
        assertFalse(e.changed(true));
        assertTrue(e.changed(false));
        assertEquals(false, e.last());
    }
}
