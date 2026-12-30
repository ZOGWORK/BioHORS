package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.horizon36596.simloop.fakehardware.FakeServo;
import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * The turret: gear arithmetic, angle to servo position, soft limits, aiming at a
 * field point and the arrival estimate.
 */
class TurretControllerTest {

    private final FakeTimer clock = new FakeTimer();
    private final FakeServo servo = new FakeServo();

    @BeforeEach
    void freshRobot() {
        OpMode.blackboard.clear();
    }

    private TurretController turret() {
        return new TurretController(servo, new TurretGuard(null), SimElapsedTime.factory(clock));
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
        assertEquals(0.6, servo.getPosition(), 0.001, "31.5 of 315 deg is a tenth of the travel");
        t.setAngleDeg(-126.0);
        settle(t);
        assertEquals(0.1, servo.getPosition(), 0.001);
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

    /** Every position the servo is sent, one a loop, for a target; checks the speed and acceleration limits on the way. */
    private int moves(TurretController t, double seconds, java.util.function.DoubleUnaryOperator targetAt) {
        int moves = 0;
        double lastSpeed = 0.0, last = servo.getPosition();
        for (int i = 1; i <= Math.round(seconds / 0.02); i++) {
            clock.advance(0.02);
            t.setAngleDeg(targetAt.applyAsDouble(i * 0.02));
            assertEquals(last, servo.getPosition(), 0.0, "written once a loop, in update()");
            t.update();
            double speed = (servo.getPosition() - last) * V2Constants.SERVO_RANGE_DEG / 0.02;
            if (servo.getPosition() != last) moves++;
            last = servo.getPosition();
            assertTrue(Math.abs(speed) <= V2Constants.TURRET_MAX_SPEED_DEG_PER_S + 1e-6, "too fast at tick " + i + ": " + speed);
            assertTrue(Math.abs(speed - lastSpeed) <= V2Constants.TURRET_MAX_ACCEL_DEG_PER_S2 * 0.02 + 1e-6,
                    "too hard at tick " + i + ": " + lastSpeed + " to " + speed);
            lastSpeed = speed;
        }
        return moves;
    }

    @Test
    void aBigTurnSpeedsUpCruisesAndSlowsDown() {
        TurretController t = turret();
        double[] was = {0.0};
        double there = V2Constants.TURRET_MAX_SPEED_DEG_PER_S / V2Constants.TURRET_MAX_ACCEL_DEG_PER_S2 + 90.0 / V2Constants.TURRET_MAX_SPEED_DEG_PER_S;
        moves(t, there + 0.06, x -> {
            assertTrue(t.setpointDeg() >= was[0] && t.setpointDeg() <= 90.0 + 1e-9, "never back or past: " + t.setpointDeg());
            was[0] = t.setpointDeg();
            return 90.0;
        });
        assertEquals(90.0, t.setpointDeg(), 1e-9, "there in the time a trapezoid takes");
    }

    /** A still robot's position is never quite still. The servo must not feel that (the team, 2026-12-30). */
    @Test
    void aStillRobotLeavesTheServoAlone() {
        TurretController t = turret();
        java.util.Random r = new java.util.Random(1);
        moves(t, 2.0, x -> 40.0);
        int moves = moves(t, 10.0, x -> 40.0 + 0.1 * r.nextGaussian());
        assertTrue(moves <= 15, "0.1 deg of noise for 500 loops: moved " + moves);
        assertEquals(40.0, t.setpointDeg(), V2Constants.TURRET_QUIET_DEG);
    }

    /** The robot turning at 90 deg/s, then stopping: a little behind on the way, there soon after, never past. */
    @Test
    void trackingATurningRobotTrailsALittleAndNeverGoesPast() {
        TurretController t = turret();
        moves(t, 2.0, x -> {
            assertTrue(t.setpointDeg() <= 90.0 + 1e-9, "past the aim: " + t.setpointDeg());
            if (x > 0.5 && x <= 1.0) assertEquals(90.0 * (x - 0.02), t.setpointDeg(), 10.0, "trailing at " + x);
            return 90.0 * Math.min(x, 1.0);
        });
        assertEquals(90.0, t.setpointDeg(), 1e-9);
    }

    /** The robot spinning faster than the turret may go, there and back: the limits still hold. */
    @Test
    void aSpinningRobotNeverRushesTheServo() {
        TurretController t = turret();
        moves(t, 4.0, x -> x < 0.5 ? 300.0 * x : x < 1.5 ? 300.0 * (1.0 - x) : x < 2.5 ? 150.0 : -150.0);
    }

    /** STOP leaves the turret alone; the next OpMode takes it to forward from there, gently. */
    @Test
    void theNextOpModeStartsFromWhereTheLastOneLeftIt() {
        TurretController first = turret();
        first.setAngleDeg(90.0);
        settle(first);
        double left = servo.getPosition();
        TurretController next = turret();
        assertEquals(left, servo.getPosition(), 0.0, "INIT does not throw it");
        moves(next, 2.0, x -> 0.0);
        assertEquals(0.0, next.setpointDeg(), 1e-9);
    }

    @Test
    void withProfilesOffEveryMoveIsSentWhole() {
        boolean saved = V2Constants.SERVO_PROFILES_ENABLED;
        try {
            V2Constants.SERVO_PROFILES_ENABLED = false;
            TurretController t = turret();
            t.setAngleDeg(90.0);
            t.update();
            assertEquals(TurretController.servoPositionFor(90.0), servo.getPosition(), 1e-12);
        } finally {
            V2Constants.SERVO_PROFILES_ENABLED = saved;
        }
    }
}
