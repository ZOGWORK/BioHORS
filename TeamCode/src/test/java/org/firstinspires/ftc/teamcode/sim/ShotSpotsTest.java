package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.ShotMap;
import org.junit.jupiter.api.Test;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

/** The Shot Lab's saved spots, their blend, the mirror, and the table it will and will not export. */
class ShotSpotsTest {

    static ShotSpots.Spot spot(double x, double y, double rpm, String name) {
        ShotSpots.Spot s = new ShotSpots.Spot();
        double[] a = FieldTargets.shotAimPoint(Alliance.RED, FieldTargets.Cell.SOUTH);
        s.x = x;
        s.y = y;
        s.aimX = a[0];
        s.aimY = a[1];
        s.rpm = rpm;
        s.hoodDeg = 21;
        s.name = name;
        return s;
    }

    /** A spot whose speed is the middle of what scores from there (hood 21, today's aim point, this grip). */
    static ShotSpots.Spot bestSpot(double x, double y, double grip, String name) {
        double[] a = FieldTargets.shotAimPoint(Alliance.RED, FieldTargets.Cell.SOUTH);
        int[] w = ShotLab.window(new ShotCalc.Shot().pivot(x, y).aim(a[0], a[1]).hood(21).grip(grip));
        assertNotNull(w, "something scores from " + x + ", " + y);
        return spot(x, y, Math.round((w[0] + w[1]) / 20.0) * 10.0, name);
    }

    @Test
    void theBlendIsTheSpotOnItTheNearerBetweenAndNothingFarAway() {
        List<ShotSpots.Spot> s = new ArrayList<>();
        s.add(spot(-40, -50, 3100, "A"));
        s.add(spot(-30, -50, 3300, "B"));
        assertEquals(3100, ShotSpots.blend(s, Alliance.RED, FieldTargets.Cell.SOUTH, -40, -50)[0], 1e-9);
        assertEquals(3200, ShotSpots.blend(s, Alliance.RED, FieldTargets.Cell.SOUTH, -35, -50)[0], 1e-9, "halfway");
        assertTrue(ShotSpots.blend(s, Alliance.RED, FieldTargets.Cell.SOUTH, -38, -50)[0] < 3200, "nearer A, nearer A's speed");
        assertNull(ShotSpots.blend(s, Alliance.RED, FieldTargets.Cell.SOUTH, -60, -30), "too far from any spot");
        assertNull(ShotSpots.blend(s, Alliance.RED, FieldTargets.Cell.NORTH, -40, 50), "no spots for that cell");
    }

    @Test
    void mirroredSpotsShootTheSameInEveryCell() {
        ShotSpots.Spot s = spot(-44, -52, 3150, "A");
        s.aimX += 2;   // off the middle, so a wrong mirror shows
        ShotCalc.Result here = ShotCalc.shoot(new ShotCalc.Shot().pivot(s.x, s.y).aim(s.aimX, s.aimY).rpm(s.rpm).hood(21).grip(ShotLab.ROBOT_GRIP));
        List<ShotSpots.Spot> all = ShotSpots.mirrorToAll(java.util.Collections.singletonList(s), Alliance.RED, FieldTargets.Cell.SOUTH);
        assertEquals(4, all.size());
        for (ShotSpots.Spot m : all) {
            ShotCalc.Result r = ShotCalc.shoot(new ShotCalc.Shot().pivot(m.x, m.y).target(m.alliance, m.cell).aim(m.aimX, m.aimY).rpm(m.rpm)
                    .hood(m.hoodDeg).grip(ShotLab.ROBOT_GRIP));
            assertEquals(here.scored, r.scored, m.alliance + " " + m.cell);
            assertEquals(here.spareIn, r.spareIn, 1e-6, m.alliance + " " + m.cell);
        }
        ShotSpots.Spot back = ShotSpots.moved(ShotSpots.moved(s, Alliance.BLUE, FieldTargets.Cell.SOUTH), Alliance.RED, FieldTargets.Cell.SOUTH);
        assertEquals(s.x, back.x, 1e-9);
        assertEquals(s.aimY, back.aimY, 1e-9);
    }

    @Test
    void spotsAreSavedAndReadBack() throws Exception {
        Path f = Files.createTempFile("spots", ".csv");
        List<ShotSpots.Spot> s = new ArrayList<>();
        s.add(spot(-40, -50, 3100, "A"));
        s.add(ShotSpots.moved(spot(-30, -56, 3200, "B"), Alliance.BLUE, FieldTargets.Cell.NORTH));
        ShotSpots.write(f, s, "test");
        List<ShotSpots.Spot> back = ShotSpots.read(f);
        assertEquals(2, back.size());
        assertEquals(Alliance.BLUE, back.get(1).alliance);
        assertEquals(s.get(1).y, back.get(1).y, 0.05);
        assertEquals("A", back.get(0).name);
        Files.delete(f);
    }

    @Test
    void aTableWithAMissIsNotExportedAndTheMissesAreListed() throws Exception {
        ShotLab lab = ShotLabTest.lab();
        lab.exportFile = Files.createTempFile("map", ".csv");
        Files.delete(lab.exportFile);
        lab.spotsFile = Files.createTempFile("spots", ".csv");
        lab.spots = new ArrayList<>();
        lab.spots.add(bestSpot(-44, -56, ShotLab.ROBOT_GRIP, "S1"));
        lab.spots.add(spot(-52, -58, 2500, "S2"));   // far too slow: falls short
        lab.spotsVersion++;
        assertFalse(lab.exportTable(), "a spot's neighbourhood misses: refused");
        assertFalse(Files.exists(lab.exportFile), "nothing written");
        assertFalse(lab.tableMisses.isEmpty());
        assertTrue(lab.view().fields.get("spotsText").contains("MISS"), lab.view().fields.get("spotsText"));
        lab.spots.remove(1);
        lab.spotsVersion++;
        assertTrue(lab.exportTable(), lab.view().status);
        ShotMap map = ShotMap.parse(new String(Files.readAllBytes(lab.exportFile), java.nio.charset.StandardCharsets.UTF_8));
        assertNotNull(map.at(Alliance.RED, FieldTargets.Cell.SOUTH, -44, -56), "the robot's reader finds the spot");
        assertNull(map.at(Alliance.RED, FieldTargets.Cell.SOUTH, -60, -25), "and nothing far from it");
        Files.delete(lab.exportFile);
        Files.deleteIfExists(lab.spotsFile);
    }

    @Test
    void theLabAddsPicksAndFollowsSpots() {
        ShotLab lab = ShotLabTest.lab();
        lab.spots = new ArrayList<>();
        lab.edit("manual", "false");
        lab.dragRobot(-40, -50);
        lab.edit("rpm", "3100");
        lab.command("addSpot");
        lab.dragRobot(-30, -50);
        lab.edit("rpm", "3300");
        lab.command("addSpot");
        assertEquals(2, lab.spotsHere().size());
        lab.edit("follow", "true");
        lab.dragRobot(-35, -50);
        assertEquals(3200, lab.rpm, 15, "between the two, the blend");
        lab.command("mirrorSpots");
        assertEquals(8, lab.spots.size(), "two spots in each of four cells");
    }
}
