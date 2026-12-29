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

    /** Every loop at the same command, as an OpMode does, until the profile is done. */
    private void settle(TurretController t) {
        for (int i = 0; i < 100; i++) {
            clock.advance(0.02);
            t.update();
        }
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
        settle(t);
        assertEquals(0.6, servo.getPosition(), 1e-9, "31.5 of 315 deg is a tenth of the travel");
        t.setAngleDeg(-126.0);
        settle(t);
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

    @Test
    void aBigTurnSpeedsUpCruisesAndSlowsDown() {
        TurretController t = turret();
        t.setAngleDeg(90.0);
        double last = 0.0, lastSpeed = 0.0, peak = 0.0, there = Double.NaN;
        for (int i = 1; i <= 50; i++) {
            clock.advance(0.02);
            t.setAngleDeg(90.0);
            double speed = (t.setpointDeg() - last) / 0.02;
            assertTrue(speed >= 0.0 && t.setpointDeg() <= 90.0 + 1e-9, "never back or past, tick " + i + ": " + t.setpointDeg());
            assertTrue(Math.abs(speed - lastSpeed) <= 1500.0 * 0.02 + 1e-6, "no more than 1500 deg/s^2, tick " + i);
            peak = Math.max(peak, speed);
            last = t.setpointDeg();
            lastSpeed = speed;
            if (Double.isNaN(there) && last == 90.0) there = i * 0.02;
        }
        assertEquals(240.0, peak, 1e-6, "it cruises at the top speed");
        assertEquals(90.0 / 240.0 + 240.0 / 1500.0, there, 0.05, "the time a trapezoid takes");
        assertEquals(TurretController.servoPositionFor(90.0), servo.getPosition(), 1e-12);
    }

    /** The robot spinning at 180 deg/s: the servo is sent the aim itself, not a lagging one. */
    @Test
    void trackingATurningRobotAddsNoLag() {
        TurretController t = turret();
        for (int i = 1; i <= 40; i++) {
            clock.advance(0.02);
            t.update();
            t.setAngleDeg(3.6 * i);
            assertEquals(3.6 * i, t.setpointDeg(), 1e-9, "tick " + i);
        }
    }

    /** A jump while the target moves: it catches up and is then exactly on it. */
    @Test
    void afterAJumpItCatchesAMovingTarget() {
        TurretController t = turret();
        for (int i = 1; i <= 40; i++) {
            clock.advance(0.02);
            t.update();
            t.setAngleDeg(60.0 + i);
        }
        assertEquals(100.0, t.setpointDeg(), 1e-9);
    }

    @Test
    void theEndOfAnOpModeSendsItTheWholeWay() {
        TurretController t = turret();
        t.setAngleDeg(90.0);
        t.finishMove();
        assertEquals(TurretController.servoPositionFor(90.0), servo.getPosition(), 1e-12);
    }

    @Test
    void withProfilesOffEveryMoveIsSentWhole() {
        boolean saved = V2Constants.SERVO_PROFILES_ENABLED;
        try {
            V2Constants.SERVO_PROFILES_ENABLED = false;
            TurretController t = turret();
            t.setAngleDeg(90.0);
            assertEquals(TurretController.servoPositionFor(90.0), servo.getPosition(), 1e-12);
        } finally {
            V2Constants.SERVO_PROFILES_ENABLED = saved;
        }
    }
}
