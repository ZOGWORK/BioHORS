package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.auto.V2ShootingZone;
import org.firstinspires.ftc.teamcode.sim.desktop.ShotLabView;
import org.junit.jupiter.api.Test;

import java.util.Locale;

/** The Shot Lab's controller, with no window: what dragging, typing and the buttons do (docs/SHOT_LAB.md). */
class ShotLabTest {

    /** A Lab whose background work runs at once, on the caller's thread. */
    static ShotLab lab() {
        ShotLab lab = new ShotLab();
        lab.background = false;
        return lab;
    }

    @Test
    void draggingTheRobotStaysOnTheFieldAndInTheShootingArea() {
        ShotLab lab = lab();
        lab.dragRobot(-200, -200);
        assertEquals(-ShotLab.FIELD_LIMIT_IN, lab.robotX, 1e-9);
        assertEquals(-ShotLab.FIELD_LIMIT_IN, lab.robotY, 1e-9);
        lab.dragRobot(30, 0);   // onto BLUE's half and level with the hive
        assertEquals(-V2ShootingZone.MARGIN_IN, lab.robotX, 1e-9, "RED's half only");
        assertEquals(-(V2ShootingZone.CELL_OUTER_FACE_IN + V2ShootingZone.MARGIN_IN), lab.robotY, 1e-9, "outboard of the south cell");
        lab.edit("alliance", "BLUE");
        lab.dragRobot(-30, 0);
        assertTrue(lab.robotX >= V2ShootingZone.MARGIN_IN && lab.robotY >= V2ShootingZone.CELL_OUTER_FACE_IN, "BLUE's north cell: " + lab.robotX + ", " + lab.robotY);
        lab.dragAim(50, 50);
        double[] m = FieldTargets.cellAimPoint(Alliance.BLUE, FieldTargets.Cell.NORTH);
        assertEquals(m[0] + BiobuzzHive.HALF_WIDTH_X_IN, lab.aimX, 1e-9, "the aim point stays on the cell");
        assertEquals(m[1] + FieldTargets.CELL_CENTRE_FROM_PIVOT_IN + 6, lab.aimY, 1e-9);
    }

    @Test
    void aTypedNumberIsClampedTooAndNonsenseIsIgnored() {
        ShotLab lab = lab();
        lab.edit("robotY", "0");
        assertTrue(lab.robotY <= -V2ShootingZone.CELL_OUTER_FACE_IN);
        double rpm = lab.rpm;
        lab.edit("rpm", "fast");
        assertEquals(rpm, lab.rpm, 1e-9);
        assertTrue(lab.view().status.contains("not a number"));
        lab.edit("hoodDeg", "40");
        assertEquals(25, lab.hoodDeg, 1e-9, "the hood's flattest");
    }

    @Test
    void anAnswerForAnOlderShotIsDropped() {
        ShotLab lab = lab();
        long before = lab.gen;
        ShotLab.Answer old = ShotLab.compute(lab.shot(), null);
        lab.dragRobot(-40, -50);
        assertFalse(lab.accept(before, old), "the robot moved: the old answer must not show");
        assertFalse(lab.view().arcIsPhysics, "still the quick path");
        lab.dragEnded();
        ShotLabView v = lab.view();
        assertTrue(v.arcIsPhysics, "the new answer shows");
        assertTrue(v.verdict.startsWith("IN") || v.verdict.startsWith("OUT"), v.verdict);
    }

    @Test
    void mirroringGivesTheSameShot() {
        ShotLab lab = lab();
        lab.dragRobot(-40, -55);
        lab.dragEnded();
        ShotLabView a = lab.view();
        lab.command("mirrorAlliance");
        ShotLabView b = lab.view();
        lab.command("mirrorCell");
        ShotLabView c = lab.view();
        assertFalse(b.red);
        assertEquals(a.verdict, b.verdict);
        assertEquals(a.verdict, c.verdict);
        assertEquals(a.crossAcrossIn, b.crossAcrossIn, 1e-6, "as the robot sees it, the same");
        assertEquals(-a.crossAcrossIn, c.crossAcrossIn, 1e-6, "a reflection: left and right swap as the robot sees it");
        assertEquals(a.crossUpIn, c.crossUpIn, 1e-6);
        assertEquals(-a.robotX, b.robotX, 1e-9);
        assertEquals(-a.robotY, b.robotY, 1e-9);
        assertEquals(b.robotY, -c.robotY, 1e-9);
    }

    @Test
    void manualTurnsTheRobotAndTheTurretModeDoesNot() {
        ShotLab lab = lab();
        lab.dragRobot(-50, -50);
        double[] p = lab.pivot();
        assertEquals(Math.atan2(lab.aimY - p[1], lab.aimX - p[0]), lab.headingRad, 1e-6, "MANUAL faces the aim point");
        lab.edit("manual", "false");
        lab.edit("headingDeg", "0");
        lab.dragRobot(-30, -40);
        assertEquals(0, lab.headingRad, 1e-9, "the turret turns, the robot does not");
        assertTrue(lab.view().lines.stream().anyMatch(l -> l.contains("turret")));
    }

    @Test
    void bestShotSetsTheMiddleOfTheScoringSpeeds() {
        ShotLab lab = lab();
        lab.edit("rpm", "2500");
        lab.dragEnded();
        assertTrue(lab.view().verdict.startsWith("OUT"), "2500 rpm falls short");
        lab.command("bestShot");
        int[] w = ShotLab.window(lab.shot());
        assertEquals((w[0] + w[1]) / 2.0, lab.rpm, 10.0);
        assertTrue(lab.view().verdict.startsWith("IN"), lab.view().verdict);
        assertTrue(lab.view().room.contains("slower"), lab.view().room);
    }

    @Test
    void bestAimFindsAsMuchRoomAsTodaysAim() {
        ShotLab lab = lab();
        lab.edit("manual", "false");
        lab.dragRobot(-58, -40);   // well to the side
        int today = ShotLab.robustness(lab.shot());
        lab.command("bestAim");
        assertTrue(ShotLab.robustness(lab.shot()) >= today);
    }

    /** With the robot's grip, the Lab agrees with ShotTableTest: today's fixed-hood table scores from 44 in out. */
    @Test
    void withTheRobotsGripTodaysFixedHoodTableScoresFrom44InchesOut() {
        for (int d = 44; d <= 72; d += 4) {
            for (int b : new int[] {0, 40}) {
                double[] p = ShotCalcTest.spot(d, b);
                if (p[1] < -ShotLab.FIELD_LIMIT_IN) continue;
                assertTrue(ShotLab.heatLevelFixedTable(p, Alliance.RED, FieldTargets.Cell.SOUTH, ShotLab.FIXED_HOOD_DEG, ShotLab.ROBOT_GRIP, 0) >= 1,
                        d + " in, " + b + " deg side");
            }
        }
    }

    @Test
    void theRealVolleysShowAndATestShotIsSaved() throws Exception {
        ShotLab lab = lab();
        java.nio.file.Path copy = java.nio.file.Files.createTempFile("volleys", ".csv");
        java.nio.file.Files.copy(lab.csv, copy, java.nio.file.StandardCopyOption.REPLACE_EXISTING);
        lab.csv = copy;
        lab.loadVolleys();
        int before = lab.view().marks.size();
        assertTrue(before >= 6, "the real volleys are on the field, one mark a spot");
        lab.edit("tsDistance", "40");
        lab.edit("tsRpm", "3100");
        lab.edit("tsMade", "3");
        lab.edit("tsShort", "1");
        lab.command("saveTestShot");
        assertEquals(before + 1, lab.view().marks.size(), lab.view().status);
        ShotFit.Volley last = lab.volleys.get(lab.volleys.size() - 1);
        assertEquals(40, last.distanceIn, 1e-9);
        assertEquals(1, last.shortCount());
        lab.edit("tsRpm", "");
        lab.command("saveTestShot");
        assertEquals(before + 1, lab.view().marks.size(), "nothing saved without a speed");
        assertTrue(lab.view().status.contains("rpm"), lab.view().status);
        lab.clickMark(0);
        assertEquals(lab.volleys.get(0).wheelRpm, lab.rpm, 1e-9, "a click puts the robot where the volley was, at its speed");
        java.nio.file.Files.delete(copy);
    }

    /** The physics answer's own time, after a warm-up: the window's target is 0.2 s from letting go. */
    @Test
    void theFirstAnswerIsQuick() {
        ShotLab lab = lab();
        for (int i = 0; i < 5; i++) ShotLab.compute(lab.shot(), lab.todayShot());
        long t0 = System.nanoTime();   // timing the tool, not a simulated clock
        int n = 10;
        for (int i = 0; i < n; i++) ShotLab.compute(lab.shot().rpm(3100 + 10 * i), lab.todayShot());
        double ms = (System.nanoTime() - t0) / 1e6 / n;
        long t1 = System.nanoTime();
        ShotLab.Answer a = ShotLab.compute(lab.shot(), null);
        ShotLab.room(lab.shot(), a);
        double roomMs = (System.nanoTime() - t1) / 1e6;
        System.out.printf(Locale.ROOT, "SHOTLAB first answer %.0f ms, room for error %.0f ms%n", ms, roomMs);
        assertTrue(ms < 1000, "the first answer took " + ms + " ms");
    }

    /** Where today's settings have the least room: the heat map for the Comp TeleOp's MANUAL and turret mode and the
     *  V3 Testing table, RED's south cell, hood 21, the robot's grip, no drag. Rows: y; columns: x; 0 miss, 1 little
     *  room, 2 plenty, . outside the shooting area. */
    @Test
    @org.junit.jupiter.api.condition.EnabledIfSystemProperty(named = "sim.sweeps", matches = "true")
    void todaysRoomIsPrinted() {
        for (int rule = 0; rule < 3; rule++) {
            int r = rule;
            System.out.println("HEAT " + new String[] {"Comp MANUAL (3150 rpm)", "Comp turret mode (ShotTable.rpmAt)", "V3 Testing (fixedHoodRpmAt)"}[rule]);
            for (int y = -22; y >= -62; y -= 4) {
                StringBuilder row = new StringBuilder(String.format(Locale.ROOT, "HEAT y=%4d:", y));
                int yy = y;
                String cells = java.util.stream.IntStream.rangeClosed(0, 15).parallel().mapToObj(k -> {
                    double x = -62 + 4 * k;
                    double[] c = ShotLab.clampRobot(Alliance.RED, FieldTargets.Cell.SOUTH, x, yy);
                    if (c[0] != x || c[1] != yy) return " .";
                    double[] p = {x, yy};
                    int l = r == 2 ? ShotLab.heatLevelFixedTable(p, Alliance.RED, FieldTargets.Cell.SOUTH, 21, ShotLab.ROBOT_GRIP, 0)
                            : ShotLab.heatLevel(p, Alliance.RED, FieldTargets.Cell.SOUTH, r == 0, false, 21, ShotLab.ROBOT_GRIP, 0);
                    return " " + l;
                }).collect(java.util.stream.Collectors.joining());
                System.out.println(row + cells);
            }
        }
    }
}
