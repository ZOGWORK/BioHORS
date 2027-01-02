package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.ShotMap;
import org.junit.jupiter.api.Test;

/** aim/ShotMap, the robot's reader of the Shot Lab's table: answers on the table, null (today's table) off it. */
class ShotMapTest {

    /** A small made-up map round (-40, -50), RED's south cell: speeds well away from today's, so it shows. */
    static final String SAMPLE = sample(3600);

    static String sample(double rpm) {
        StringBuilder b = new StringBuilder("# a made-up map for the tests\nstep_in,4\n");
        for (int x = -48; x <= -32; x += 4) {
            for (int y = -56; y <= -44; y += 4) {
                b.append(String.format(java.util.Locale.ROOT, "point,RED,SOUTH,%d,%d,%.0f,21.0,%.1f,-16.0%n", x, y, rpm + (x + 40) * 5, -12.75 + (y + 50) * 0.25));
            }
        }
        return b.toString();
    }

    @Test
    void onTheTableItBlendsTheFourPointsAround() {
        ShotMap m = ShotMap.parse(SAMPLE);
        ShotMap.Shot s = m.at(Alliance.RED, FieldTargets.Cell.SOUTH, -40, -48);
        assertNotNull(s);
        assertEquals(3600, s.rpm, 1e-9);
        ShotMap.Shot half = m.at(Alliance.RED, FieldTargets.Cell.SOUTH, -38, -48);
        assertEquals(3610, half.rpm, 1e-9, "halfway between 3600 and 3620");
        assertEquals(21.0, half.hoodDeg, 1e-9);
        assertEquals(-12.25, half.aimX, 0.06, "the sample prints it to 0.1 in");
    }

    @Test
    void offTheTableOrWithNoPositionItGivesNothing() {
        ShotMap m = ShotMap.parse(SAMPLE);
        assertNull(m.at(Alliance.RED, FieldTargets.Cell.SOUTH, -20, -50), "off the table");
        assertNull(m.at(Alliance.RED, FieldTargets.Cell.NORTH, -40, 50), "a cell it has no points for");
        assertNull(m.at(Alliance.BLUE, FieldTargets.Cell.SOUTH, -40, -50));
        assertNull(m.at(Alliance.RED, FieldTargets.Cell.SOUTH, Double.NaN, -50), "no position");
    }

    @Test
    void aMissingOrBrokenFileGivesNoMapAtAll() {
        assertNull(ShotMap.parseOrNull(null), "missing");
        assertNull(ShotMap.parseOrNull(""), "empty");
        assertNull(ShotMap.parseOrNull(SAMPLE.replaceFirst("3600", "NaN")), "a NaN");
        assertNull(ShotMap.parseOrNull(SAMPLE.replaceFirst("3600", "9000")), "a speed no wheel makes");
        assertNull(ShotMap.parseOrNull(SAMPLE.replaceFirst("21.0", "45.0")), "a hood past its end");
        assertNull(ShotMap.parseOrNull(SAMPLE + "point,RED,SOUTH,-40,-50,3000\n"), "a short line");
        assertNull(ShotMap.parseOrNull(SAMPLE + "point,GREEN,SOUTH,-40,-50,3000,21,-12,-16\n"), "no such alliance");
        assertNull(ShotMap.parseOrNull(SAMPLE + "point,RED,SOUTH,-41,-50,3000,21,-12,-16\n"), "off the grid");
        assertNull(ShotMap.parseOrNull(SAMPLE + "point,RED,SOUTH,-40,-50,3000,21,30,30\n"), "an aim point nowhere near the cell");
        assertNull(ShotMap.parseOrNull("step_in,4\n"), "no points");
        assertNotNull(ShotMap.parseOrNull(SAMPLE));
    }

    /** By a wall the table has no points beyond: the ones it has answer, if the position is nearer them. */
    @Test
    void atTheTablesEdgeThePointsItHasAnswer() {
        ShotMap m = ShotMap.parse(SAMPLE);   // y from -56 to -44
        ShotMap.Shot edge = m.at(Alliance.RED, FieldTargets.Cell.SOUTH, -40, -57);   // a quarter step past the last row
        assertNotNull(edge);
        assertEquals(3600, edge.rpm, 1e-9, "the last row's speed");
        assertNull(m.at(Alliance.RED, FieldTargets.Cell.SOUTH, -40, -59), "three quarters past: nearer nothing");
        assertNull(m.at(Alliance.RED, FieldTargets.Cell.SOUTH, -40, -60), "on a missing point");
    }
}
