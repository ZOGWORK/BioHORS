package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.FieldTargets.Cell;
import org.firstinspires.ftc.teamcode.auto.V2ShootingZone;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.vision.HiveVision;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

/** HiveVision on sightings from SimLoop's camera (HiveCameraSim), without the teleop. */
class HiveVisionTest {

    private static final double PIVOT_BEHIND_IN = 0.21;   // MEASURED FROM CAD: the turret pivot, heading 0

    private static final double PITCH = V2Constants.HIVE_CAMERA_PITCH_UP_DEG;
    private static final double LENS_UP = V2Constants.HIVE_CAMERA_UP_IN, LENS_FORWARD = V2Constants.HIVE_CAMERA_FORWARD_IN;

    @AfterEach
    void putTheMountBack() {
        V2Constants.HIVE_CAMERA_PITCH_UP_DEG = PITCH;
        V2Constants.HIVE_CAMERA_UP_IN = LENS_UP;
        V2Constants.HIVE_CAMERA_FORWARD_IN = LENS_FORWARD;
    }

    /** The default pitch does its job: from every legal shooting spot, turret on the cell, the up
     *  cell's four tags are all read and used, wherever the lens ends up in the range planned for. */
    @Test
    void atTheDefaultPitchEveryShootingSpotSeesAllFourTags() {
        for (double up : new double[] {12.0, 14.0, 16.0}) {
            for (double forward : new double[] {0.0, 3.0, 6.0}) {
                V2Constants.HIVE_CAMERA_UP_IN = up;
                V2Constants.HIVE_CAMERA_FORWARD_IN = forward;
                for (Alliance hive : Alliance.values()) for (Cell cell : Cell.values()) everySpotSeesFour(hive, cell);
            }
        }
    }

    private static void everySpotSeesFour(Alliance hive, Cell cell) {
        double tilt = cell == Cell.NORTH ? 30.0 : -30.0;
        double[] aim = FieldTargets.cellAimPoint(hive, cell);
        int spots = 0;
        for (double x = -70.0; x <= 70.0; x += 2.0) {
            for (double y = -70.0; y <= 70.0; y += 2.0) {
                double toCell = Math.atan2(aim[1] - y, aim[0] - x);
                if (!V2ShootingZone.inZone(hive, cell, new Pose(x, y, toCell))) continue;
                spots++;
                double[] seen = null;
                for (double[] s : HiveCameraSim.observe(x, y, toCell, tilt, tilt)) {
                    if (s[0] == hive.ordinal() && s[1] == cell.ordinal()) seen = s;
                }
                String at = hive + " " + cell + " from " + x + ", " + y + ", lens " + V2Constants.HIVE_CAMERA_UP_IN
                        + " up " + V2Constants.HIVE_CAMERA_FORWARD_IN + " ahead";
                assertTrue(seen != null, "sees nothing: " + at);
                assertEquals(4.0, seen[2], 0.0, "whole tags: " + at);
                HiveVision vision = new HiveVision();
                List<double[]> one = new ArrayList<>();
                one.add(seen);
                vision.see(HiveCameraSim.sightings(one), 1.0);
                assertEquals(cell, vision.upCell(hive), at + " " + vision.lastReject());
            }
        }
        assertTrue(spots > 200, "the zone was covered: " + spots);
    }

    /** A robot standing still, heading 0, that believes a pose and turret command and sees the hives. */
    private static final class Still {
        final HiveVision vision = new HiveVision();
        double x, y, dirDeg;                    // the truth: the drive centre, and where the turret points
        double believedX, believedY, commandDeg;
        double redTilt = -30.0, blueTilt = 30.0;
        double now;
        int seen;

        Still(double x, double y, double dirDeg) {
            this.x = believedX = x;
            this.y = believedY = y;
            this.dirDeg = commandDeg = dirDeg;
        }

        /** One 10 Hz frame, seen at once, after half a second of standing still. */
        void frame() {
            if (now == 0.0) for (; now < 0.5; now += 0.02) move();
            now += 0.1;
            move();
            List<double[]> s = HiveCameraSim.observe(x - PIVOT_BEHIND_IN, y, Math.toRadians(dirDeg), redTilt, blueTilt);
            seen = s.size();
            vision.see(HiveCameraSim.sightings(s), now);
        }

        void frames(int n) { for (int i = 0; i < n; i++) frame(); }

        private void move() { vision.recordMotion(now, believedX, believedY, 0.0, commandDeg, commandDeg); }
    }

    /** From (x, y), the turret toward a hive's pivot. */
    private static Still facingHive(double x, double y, Alliance hive) {
        double hx = hive == Alliance.RED ? -12.75 : 12.75;
        return new Still(x, y, Math.toDegrees(Math.atan2(-y, hx - x)));
    }

    @Test
    void saysWhichCellIsUpForBothHivesBothWaysFromAllRound() {
        for (Alliance hive : Alliance.values()) {
            double hx = hive == Alliance.RED ? -12.75 : 12.75;
            for (Cell up : Cell.values()) {
                double side = up == Cell.NORTH ? 1.0 : -1.0;   // the tags face the side that is up
                for (double across : new double[] {-35.0, 0.0, 35.0}) {
                    Still r = facingHive(hx + across, side * 55.0, hive);
                    r.redTilt = r.blueTilt = side * 30.0;
                    r.frame();
                    String at = hive + " " + up + " up, " + across + " across";
                    assertTrue(r.seen > 0, "sees tags: " + at);
                    assertEquals(up, r.vision.upCell(hive), at + " " + r.vision.lastReject());
                    assertEquals(0.0, r.vision.offsetXIn(), 0.02, "no false x correction: " + at);
                    assertEquals(0.0, r.vision.offsetYIn(), 0.02, "no false y correction: " + at);
                    assertEquals(0.0, r.vision.trimDeg(), 0.02, "no false trim: " + at);
                    assertTrue(r.vision.fixes() > 0, "used for the position: " + at);
                }
            }
        }
    }

    /** The cell that is DOWN, alone in the picture: its upside-down tags say the other one is up. At a
     *  30 deg pitch, as the default one looks over the top of it from here. */
    @Test
    void aDownCellsTagsSayTheOtherCellIsUp() {
        V2Constants.HIVE_CAMERA_PITCH_UP_DEG = 30.0;
        Still r = facingHive(-12.75, -55.0, Alliance.RED);   // RED south up: the north cell is down
        r.now = 1.0;
        r.vision.recordMotion(0.9, r.believedX, r.believedY, 0.0, 90.0, 90.0);
        List<double[]> north = new ArrayList<>();
        for (double[] s : HiveCameraSim.observe(r.x - PIVOT_BEHIND_IN, r.y, Math.PI / 2, -30.0, 30.0)) {
            if (s[0] == HiveCameraSim.RED && s[1] == HiveCameraSim.NORTH) north.add(s);
        }
        assertEquals(1, north.size(), "the down north cell is seen past the south one");
        r.vision.recordMotion(1.0, r.believedX, r.believedY, 0.0, 90.0, 90.0);
        r.vision.see(HiveCameraSim.sightings(north), 1.0);
        assertEquals(Cell.SOUTH, r.vision.upCell(Alliance.RED));
        assertEquals(0.0, r.vision.offsetYIn(), 0.02, "and it places the robot too");
    }

    /** A steeper camera nearly under a down cell: FIRST's roll test (R[1][1] > 0) says "up" there. */
    @Test
    void aSteepCameraUnderADownCellIsNotFooled() {
        V2Constants.HIVE_CAMERA_PITCH_UP_DEG = 45.0;
        // RED north up, so the south cell (tags at y about -11.7) is down; the lens about 14 in south.
        List<double[]> seen = HiveCameraSim.observe(-12.75, -28.5, Math.PI / 2, 30.0, 30.0);
        double[] south = null;
        for (double[] s : seen) if (s[0] == HiveCameraSim.RED && s[1] == HiveCameraSim.SOUTH) south = s;
        assertTrue(south != null, "the down cell is in the picture");
        assertTrue(south[6 + 4] > 0.0, "FIRST's test would call it up");
        HiveVision vision = new HiveVision();
        List<double[]> only = new ArrayList<>();
        only.add(south);
        vision.see(HiveCameraSim.sightings(only), 1.0);
        assertEquals(Cell.NORTH, vision.upCell(Alliance.RED), vision.lastReject());
    }

    /** From straight on and from the side: a swinging hive changes nothing. */
    @Test
    void aSwingingHiveIsIgnored() {
        int seen = 0;
        for (double across : new double[] {0.0, -35.0}) {
            for (double tilt = -22.0; tilt <= 22.0; tilt += 2.0) {
                Still r = facingHive(-12.75 + across, -55.0, Alliance.RED);
                r.believedX += 4.0;
                r.redTilt = tilt;
                r.blueTilt = tilt;
                r.frames(10);
                seen += r.seen;
                assertNull(r.vision.upCell(Alliance.RED), "tilt " + tilt);
                assertEquals(0, r.vision.fixes(), "tilt " + tilt);
                assertEquals(0.0, r.vision.offsetXIn(), 0.0, "tilt " + tilt);
            }
        }
        assertTrue(seen > 5, "some of the swing was in view: " + seen);
    }

    @Test
    void aFarOffPoseSnapsOnlyOnceEnoughFramesAgree() {
        V2Constants.HIVE_CAMERA_PITCH_UP_DEG = 30.0;   // low enough to see both cells in one frame
        Still r = facingHive(-12.75, -55.0, Alliance.RED);
        r.believedX -= 20.0;
        for (int frame = 1; frame < V2Constants.HIVE_SNAP_FRAMES; frame++) {
            r.frame();
            assertTrue(r.vision.fixes() >= 2 * frame, "each frame shows both of the hive's cells, and counts once");
            assertEquals(0.0, r.vision.offsetXIn(), 0.0, "not yet, after " + frame + " frames");
        }
        assertEquals(0.0, r.vision.trimDeg(), 0.0, "and no turret trim from a position not believed yet");
        r.frame();
        assertEquals(20.0, r.vision.offsetXIn(), 0.1, "snapped");
    }

    /** Agreeing far frames count only in a row: a frame that fails the checks starts them over. */
    @Test
    void aRejectedFrameStartsTheFarCountOver() {
        Still r = facingHive(-12.75, -55.0, Alliance.RED);
        r.believedX -= 20.0;
        r.frames(V2Constants.HIVE_SNAP_FRAMES - 1);
        r.redTilt = r.blueTilt = -15.0;   // swinging
        r.frame();
        assertTrue(r.seen > 0 && r.vision.lastReject().contains("swinging"), "the frame was rejected: " + r.vision.lastReject());
        r.redTilt = r.blueTilt = -30.0;
        r.frames(V2Constants.HIVE_SNAP_FRAMES - 1);
        assertEquals(0.0, r.vision.offsetXIn(), 0.0, "never enough in a row");
        r.frame();
        assertEquals(20.0, r.vision.offsetXIn(), 0.1, "enough in a row");
    }

    /** The same after a long time with no tags in view. */
    @Test
    void aLongGapStartsTheFarCountOver() {
        Still r = facingHive(-12.75, -55.0, Alliance.RED);
        r.believedX -= 20.0;
        r.frames(V2Constants.HIVE_SNAP_FRAMES - 1);
        r.now += 3.0;
        r.frames(V2Constants.HIVE_SNAP_FRAMES - 1);
        assertEquals(0.0, r.vision.offsetXIn(), 0.0, "never enough in a row");
        r.frame();
        assertEquals(20.0, r.vision.offsetXIn(), 0.1, "enough in a row");
    }

    /** Far fixes that disagree with each other never move the pose. */
    @Test
    void farFixesThatDisagreeNeverSnap() {
        Still r = facingHive(-12.75, -55.0, Alliance.RED);
        double x = r.believedX;
        for (int i = 0; i < 20; i++) {
            r.believedX = x - 20.0 - 10.0 * (i % 2);
            r.frame();
        }
        assertTrue(r.vision.fixes() >= 20, "fixes");
        assertEquals(0.0, r.vision.offsetXIn(), 0.0);
    }

    /** One tag, an old frame, and a frame from before the pose was put right are all dropped. */
    @Test
    void dropsOneTagOldFramesAndFramesFromBeforeAReset() {
        Still r = facingHive(-12.75, -55.0, Alliance.RED);
        r.believedX -= 4.0;
        r.frames(20);
        assertEquals(4.0, r.vision.offsetXIn(), 0.1, "corrected first");
        r.vision.reset();
        assertEquals(0.0, r.vision.offsetXIn(), 0.0);
        List<double[]> s = HiveCameraSim.observe(r.x - PIVOT_BEHIND_IN, r.y, Math.toRadians(r.dirDeg), -30.0, 30.0);
        int before = r.vision.fixes();
        r.vision.recordMotion(r.now + 0.02, r.believedX, r.believedY, 0.0, r.commandDeg, r.commandDeg);
        for (double[] one : s) one[15] = 0.1;
        r.vision.see(HiveCameraSim.sightings(s), r.now + 0.04);
        assertEquals(before, r.vision.fixes(), "a frame from before the reset");
        for (double[] one : s) one[15] = V2Constants.HIVE_MAX_AGE_S + 0.01;
        r.vision.see(HiveCameraSim.sightings(s), r.now + 0.04);
        assertTrue(r.vision.lastReject().contains("s old"), "too old: " + r.vision.lastReject());
        for (double[] one : s) {
            one[15] = 0.0;
            one[2] = 1.0;
        }
        r.vision.recordMotion(r.now + 0.04, r.believedX, r.believedY, 0.0, r.commandDeg, r.commandDeg);
        r.vision.see(HiveCameraSim.sightings(s), r.now + 0.04);
        assertEquals(before, r.vision.fixes(), "one tag alone");
        assertEquals(Cell.SOUTH, r.vision.upCell(Alliance.RED), "which cell is up outlives the reset");
    }

    /** The turret still turning when the frame was taken: the position counts, the trim does not. */
    @Test
    void noTrimWhileTheTurretIsTurning() {
        Still r = facingHive(-12.75, -55.0, Alliance.RED);
        double aim = r.commandDeg;
        r.frame();   // settled and right: nothing to trim
        for (int i = 0; i < 20; i++) {
            r.commandDeg = aim + (i % 2 == 0 ? 5.0 : -5.0);
            r.frame();
        }
        assertTrue(r.vision.fixes() > 0);
        assertEquals(0.0, r.vision.trimDeg(), 0.0);
        r.commandDeg = aim + 5.0;
        r.frames(20);
        assertEquals(5.0, r.vision.trimDeg(), 0.1, "settled: 5 deg of command more than the turret turned");
        assertFalse(r.vision.trimDeg() < 0, "the trim adds to the command");
    }

    /** The frame is compared with where the robot was when it was taken, not with where it is now. */
    @Test
    void aMovingRobotsLateFrameIsComparedWithItsPoseThen() {
        HiveVision vision = new HiveVision();
        double speed = 40.0;   // in/s along +X
        double x0 = -70.0, y = -55.0, dir = Math.toRadians(63.0);
        for (int i = 0; i <= 50; i++) {
            double t = i * 0.02;
            vision.recordMotion(t, x0 + speed * t, y, 0.0, 63.0, 63.0);
        }
        double taken = 0.85;   // between two loops
        List<double[]> s = HiveCameraSim.observe(x0 + speed * taken - PIVOT_BEHIND_IN, y, dir, -30.0, 30.0);
        for (double[] one : s) one[15] = 1.0 - taken;
        vision.see(HiveCameraSim.sightings(s), 1.0);
        assertTrue(vision.fixes() > 0, vision.lastReject());
        assertEquals(0.0, vision.offsetXIn(), 0.02);
    }
}
