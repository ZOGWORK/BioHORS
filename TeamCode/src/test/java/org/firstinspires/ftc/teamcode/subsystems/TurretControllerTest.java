package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.horizon36596.simloop.fakehardware.FakeServo;
import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.junit.jupiter.api.Test;

/**
 * The turret: gear arithmetic, angle to servo position, soft limits, aiming at a
 * field point and the arrival estimate.
 */
class TurretControllerTest {

    private final FakeTimer clock = new FakeTimer();
    private final FakeServo servo = new FakeServo();
    private TurretController turret() {
        return new TurretController(servo, SimElapsedTime.factory(clock));
    }

    @Test
    void theGearTrainIsOneToOne() {
        // 80 T servo gear -> 20 T pinion (x4), 25 T helical -> 100 T ring (/4).
        assertEquals(1.0, V2Constants.TURRET_DEG_PER_SERVO_DEG, 1e-12);
    }

    @Test
    void theServoNeverGetsThePulseThatMakesItSpin() {
        // 2500 us made the robot's Axon spin on and on; 600-2400 us held (2026-12-27).
        turret();
        assertEquals(600.0, servo.getPwmRange().usPulseLower, 1e-9);
        assertEquals(2400.0, servo.getPwmRange().usPulseUpper, 1e-9);
    }

    @Test
    void anAngleMovesTheServoByItsShareOfTheTravel() {
        TurretController t = turret();
        assertEquals(0.5, servo.getPosition(), 1e-9, "forward is the servo's middle");
        t.setAngleDeg(31.5);
        assertEquals(0.6, servo.getPosition(), 1e-9, "31.5 of 315 deg is a tenth of the travel");
        t.setAngleDeg(-126.0);
        assertEquals(0.1, servo.getPosition(), 1e-9);
    }

    @Test
    void aShorterMeasuredTravelPullsTheLimitsIn() {
        double saved = V2Constants.SERVO_RANGE_DEG;
        try {
            V2Constants.SERVO_RANGE_DEG = 300.0;
            TurretController t = turret();
            assertFalse(t.setAngleDeg(160.0), "the servo ends at 150");
            assertEquals(150.0, t.commandDeg(), 1e-9);
            assertTrue(t.setAngleDeg(-149.0));
        } finally {
            V2Constants.SERVO_RANGE_DEG = saved;
        }
    }

    @Test
    void aTargetStraightBehindDoesNotSwingTheTurretFromEndToEnd() {
        TurretController t = turret();
        t.setAngleDeg(150.0);
        assertFalse(t.setAngleDeg(179.0));
        assertFalse(t.setAngleDeg(-179.0));
        assertEquals(V2Constants.TURRET_MAX_DEG, t.commandDeg(), 1e-9, "stays at the left end");
        assertTrue(t.setAngleDeg(-150.0), "once the right side can reach it, it goes there");
        assertFalse(t.setAngleDeg(179.0));
        assertEquals(V2Constants.TURRET_MIN_DEG, t.commandDeg(), 1e-9, "stays at the right end");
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
