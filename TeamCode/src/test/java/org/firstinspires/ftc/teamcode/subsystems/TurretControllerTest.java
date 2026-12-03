package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.horizon36596.simloop.fakehardware.FakeServo;
import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * The two-servo turret: gear arithmetic, angle to servo position, trim, soft limits, aiming at a
 * field point and the arrival estimate.
 */
class TurretControllerTest {

    private final FakeTimer clock = new FakeTimer();
    private final FakeServo left = new FakeServo();
    private final FakeServo right = new FakeServo();
    private final double savedTrim = V2Constants.TURRET_RIGHT_TRIM_POS;

    @AfterEach
    void restore() {
        V2Constants.TURRET_RIGHT_TRIM_POS = savedTrim;
    }

    private TurretController turret() {
        return new TurretController(left, right, SimElapsedTime.factory(clock));
    }

    @Test
    void theGearTrainIsOneToOne() {
        // 80 T servo gears -> 20 T pinion (x4), 25 T helical -> 100 T ring (/4).
        assertEquals(1.0, V2Constants.TURRET_DEG_PER_SERVO_DEG, 1e-12);
    }

    @Test
    void bothServosGetTheFullGoBildaPulseRange() {
        turret();
        assertEquals(500.0, left.getPwmRange().usPulseLower, 1e-9);
        assertEquals(2500.0, right.getPwmRange().usPulseUpper, 1e-9);
    }

    @Test
    void anAngleMovesBothServosTogether() {
        TurretController t = turret();
        assertEquals(V2Constants.TURRET_CENTRE_POS, left.getPosition(), 1e-9, "starts centred");
        t.setAngleDeg(30.0);
        double expected = V2Constants.TURRET_CENTRE_POS + 30.0 / V2Constants.SERVO_RANGE_DEG;
        assertEquals(expected, left.getPosition(), 1e-9);
        assertEquals(expected, right.getPosition(), 1e-9);
    }

    @Test
    void theTrimMovesOnlyTheRightServo() {
        V2Constants.TURRET_RIGHT_TRIM_POS = 0.01;
        TurretController t = turret();
        t.setAngleDeg(-45.0);
        assertEquals(left.getPosition() + 0.01, right.getPosition(), 1e-9);
    }

    @Test
    void pastALimitTheTurretStopsThereAndSaysSo() {
        TurretController t = turret();
        assertFalse(t.setAngleDeg(V2Constants.TURRET_MAX_DEG + 20.0));
        assertEquals(V2Constants.TURRET_MAX_DEG, t.commandDeg(), 1e-9);
        assertTrue(t.setAngleDeg(V2Constants.TURRET_MAX_DEG - 1.0));
    }

    @Test
    void aimingAccountsForTheChassisHeading() {
        // Target straight +Y of the robot (field north). Facing +X, the turret turns about 90 deg CCW:
        // the pivot sits TURRET_X_OFFSET_IN ahead of the drive centre (-0.21 in, behind it), so the
        // bearing is measured from there, not from the centre.
        double expected = Math.toDegrees(Math.atan2(50, -V2Constants.TURRET_X_OFFSET_IN));
        assertEquals(expected, TurretController.angleToTargetDeg(0, 0, 0.0, 0, 50), 1e-9);
        assertNotEquals(90.0, expected, 1e-3, "the pivot offset is in the aim");
        // Facing +Y already: straight ahead.
        assertEquals(0.0, TurretController.angleToTargetDeg(0, 0, Math.PI / 2, 0, 50), 1e-9);
        // Facing -Y: the target is behind, turret at 180 deg, outside the limits.
        double behind = TurretController.angleToTargetDeg(0, 0, -Math.PI / 2, 0, 50);
        assertEquals(180.0, Math.abs(behind), 1e-9);
        assertFalse(turret().aimAt(0, 0, -Math.PI / 2, 0, 50));
    }

    @Test
    void onTargetOnlyOnceTheTurretHasHadTimeToTurn() {
        TurretController t = turret();
        t.setAngleDeg(90.0);
        t.update();
        assertFalse(t.isOnTarget(), "a 90 deg turn is not instant");
        for (int i = 0; i < 50; i++) {   // 1 s at 50 Hz
            clock.advance(0.02);
            t.update();
        }
        assertTrue(t.isOnTarget());
    }
}
