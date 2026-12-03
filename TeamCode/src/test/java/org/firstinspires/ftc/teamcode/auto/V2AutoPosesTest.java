package org.firstinspires.ftc.teamcode.auto;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.junit.jupiter.api.Test;

/**
 * Every V2 shooting spot is a legal launch at the cell it shoots into, with the cell inside the
 * turret's reach from the spot's heading (V2ShootingZone), as RED and as BLUE.
 */
class V2AutoPosesTest {

    /** Each spot and the cell it shoots into, for RED. BLUE shoots the mirrored cell. */
    private static final Object[][] SPOTS = {
            {"SCORE_PRELOAD", V2AutoPoses.SCORE_PRELOAD, FieldTargets.Cell.SOUTH},
            {"SCORE_NORTH", V2AutoPoses.SCORE_NORTH, FieldTargets.Cell.NORTH},
            {"FLOWER_PICKUP (tip 2 volley)", V2AutoPoses.FLOWER_PICKUP, FieldTargets.Cell.NORTH},
            {"SCORE_SOUTH", V2AutoPoses.SCORE_SOUTH, FieldTargets.Cell.SOUTH},
    };

    @Test
    void everyShootingSpotIsInItsZoneWithTheCellInTurretReach() {
        for (Alliance alliance : Alliance.values()) {
            for (Object[] s : SPOTS) {
                FieldTargets.Cell cell = alliance == Alliance.RED ? (FieldTargets.Cell) s[2] : ((FieldTargets.Cell) s[2]).other();
                Pose spot = AutoPoses.of(alliance, (Pose) s[1]);
                assertTrue(V2ShootingZone.inZone(alliance, cell, spot), alliance + " " + s[0] + " at " + spot);
            }
        }
    }

    @Test
    void theSpotsHeadingMatters() {
        // The same spots with the chassis facing straight away from the cell put it 180 deg off the
        // turret, past its limits: the zone checks the heading, not only the position.
        for (Object[] s : SPOTS) {
            Pose p = (Pose) s[1];
            FieldTargets.Cell cell = (FieldTargets.Cell) s[2];
            double[] aim = FieldTargets.cellAimPoint(Alliance.RED, cell);
            Pose away = new Pose(p.x(), p.y(), Math.atan2(aim[1] - p.y(), aim[0] - p.x()) + Math.PI);
            assertFalse(V2ShootingZone.inZone(Alliance.RED, cell, away), s[0] + " facing away");
        }
    }
}
