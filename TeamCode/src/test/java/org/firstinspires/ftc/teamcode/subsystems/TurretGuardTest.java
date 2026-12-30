package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.horizon36596.simloop.fakehardware.FakeAnalogInput;
import org.horizon36596.simloop.fakehardware.FakeServo;
import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** The turret's servo is let go when its position wire says it is jammed or turning by itself, and only then. */
class TurretGuardTest {

    static final double DT = 0.02;
    /** The model servo's speed under load, deg/s: well under the Axon's 428 (SPEC, no load). PLACEHOLDER. */
    static final double SERVO_DEG_PER_S = 250.0;
    static final double FORWARD_V = 1.6, DEG_PER_V = -110.0;   // made up: any line will do

    private final FakeTimer clock = new FakeTimer();
    private final FakeServo servo = new FakeServo();
    private final FakeAnalogInput wire = new FakeAnalogInput(0.0, 3.3);
    /** Where the turret really is, degrees, and what is wrong with it. */
    private double realDeg = 0.0;
    private boolean stuck = false;
    private double spinDegPerS = 0.0;

    @BeforeEach
    void calibrated() {
        OpMode.blackboard.clear();
        V2Constants.TURRET_SENSE_FORWARD_VOLTS = FORWARD_V;
        V2Constants.TURRET_SENSE_DEG_PER_VOLT = DEG_PER_V;
        world();
    }

    @AfterEach
    void putBack() {
        V2Constants.TURRET_SENSE_FORWARD_VOLTS = Double.NaN;
        V2Constants.TURRET_SENSE_DEG_PER_VOLT = Double.NaN;
        OpMode.blackboard.clear();
    }

    private TurretController turret() {
        return new TurretController(servo, new TurretGuard(wire), SimElapsedTime.factory(clock));
    }

    private void world() {
        double told = (servo.getPosition() - V2Constants.TURRET_CENTRE_POS) * V2Constants.SERVO_RANGE_DEG;
        double step = SERVO_DEG_PER_S * DT;
        if (spinDegPerS != 0.0) realDeg += spinDegPerS * DT;
        else if (servo.isPwmEnabled() && !stuck) realDeg += Math.max(-step, Math.min(step, told - realDeg));
        while (realDeg > 180.0) realDeg -= 360.0;
        wire.setVoltage(FORWARD_V + realDeg / DEG_PER_V);
    }

    /** Loops at one aim; the seconds until it was let go, or -1. */
    private double run(TurretController t, double aimDeg, double seconds) {
        for (double s = 0.0; s < seconds; s += DT) {
            t.setAngleDeg(aimDeg);
            clock.advance(DT);
            t.update();
            world();
            if (t.jammed()) return s;
        }
        return -1.0;
    }

    @Test
    void aJammedTurretIsLetGoWithinASecondAndStaysOff() {
        TurretController t = turret();
        stuck = true;
        double at = run(t, 90.0, 5.0);
        assertTrue(at > 0.4 && at < 1.0, "let go after " + at + " s");
        assertFalse(servo.isPwmEnabled(), "no signal: it stops pushing");
        for (int i = 0; i < 200; i++) run(t, i % 2 == 0 ? 90.0 : -90.0, DT / 2);
        assertFalse(servo.isPwmEnabled(), "and nothing turns it back on by itself");
        assertFalse(t.isOnTarget());
        assertEquals(0.0, t.setpointDeg(), 0.01, "it knows where the turret really is");
    }

    @Test
    void aServoTurningByItselfIsLetGo() {
        for (double speed : new double[] {60.0, 200.0, 430.0, 650.0}) {
            calibrated();
            realDeg = 0.0;
            spinDegPerS = 0.0;
            servo.setPwmEnable();
            servo.setPosition(0.5);
            world();
            TurretController t = turret();
            assertEquals(-1.0, run(t, 0.0, 1.0));
            spinDegPerS = speed;
            double at = run(t, 0.0, 6.0);
            assertTrue(at > 0.0 && at < 2.5, speed + " deg/s: let go after " + at);
        }
    }

    @Test
    void aTurretHeldALittleOffIsLetGoToo() {
        TurretController t = turret();
        stuck = true;
        double at = run(t, 14.0, 5.0);
        assertTrue(at > 1.5 && at < 2.5, "let go after " + at + " s");
    }

    @Test
    void anotherTryStartsFromWhereItIsAndGetsThere() {
        TurretController t = turret();
        stuck = true;
        run(t, 90.0, 5.0);
        stuck = false;
        realDeg = 40.0;   // the driver freed it and it moved
        world();
        run(t, 90.0, DT / 2);
        t.retry();
        double before = 40.0;
        assertEquals(-1.0, run(t, 90.0, DT / 2), "running again");
        assertTrue(servo.isPwmEnabled());
        assertEquals(before, t.setpointDeg(), 1.0, "no jump");
        assertEquals(-1.0, run(t, 90.0, 2.0));
        assertEquals(90.0, realDeg, 0.5);
        assertTrue(t.isOnTarget());
    }

    @Test
    void hardDrivingNeverSetsItOff() {
        TurretController t = turret();
        java.util.Random r = new java.util.Random(1);
        for (int i = 0; i < 300; i++) {
            assertEquals(-1.0, run(t, -155.0 + 310.0 * r.nextDouble(), 0.1 + 2.0 * r.nextDouble()), "move " + i);
        }
        for (int i = 0; i < 20; i++) assertEquals(-1.0, run(t, i % 2 == 0 ? 155.0 : -155.0, 2.5), "limit to limit");
        for (double a = -150.0; a < 150.0; a += 3.0) assertEquals(-1.0, run(t, a, DT / 2), "tracking at 150 deg/s");
    }

    @Test
    void aWireThatComesOffStopsTheProtectionNotTheTurret() {
        TurretController t = turret();
        assertEquals(-1.0, run(t, 30.0, 1.0));
        for (int i = 0; i < 300; i++) {
            t.setAngleDeg(-60.0);
            clock.advance(DT);
            t.update();
            wire.setVoltage(0.0);   // 176 deg: no turret can be there
        }
        assertFalse(t.jammed());
        assertTrue(Double.isNaN(t.measuredDeg()), "and it says so");
        assertEquals(-60.0, t.setpointDeg(), 0.01);
    }

    @Test
    void withoutCalibrationNothingChanges() {
        V2Constants.TURRET_SENSE_DEG_PER_VOLT = Double.NaN;
        TurretController t = turret();
        stuck = true;
        assertEquals(-1.0, run(t, 90.0, 10.0));
        assertTrue(servo.isPwmEnabled());
        assertTrue(Double.isNaN(V2Constants.TURRET_SENSE_FORWARD_VOLTS * V2Constants.TURRET_SENSE_DEG_PER_VOLT));
    }

    @Test
    void powerOnStartsFromWhereTheTurretReallyIs() {
        realDeg = 120.0;
        world();
        TurretController t = turret();
        assertEquals(120.0, t.setpointDeg(), 0.01, "not thrown forward");
        assertEquals(-1.0, run(t, 0.0, 3.0));
        assertEquals(0.0, realDeg, 0.5, "it glides there");
    }

    @Test
    void theCalibrationFindsTheLineAndRefusesABadOne() {
        double r = FORWARD_V - 155.0 / DEG_PER_V, l = FORWARD_V + 155.0 / DEG_PER_V;
        assertArrayEquals(new double[] {FORWARD_V, DEG_PER_V}, TurretGuard.calibrate(-155.0, r, FORWARD_V, 155.0, l), 1e-9);
        assertNull(TurretGuard.calibrate(-155.0, r, FORWARD_V + 0.2, 155.0, l), "forward is off the line");
        assertNull(TurretGuard.calibrate(-155.0, 1.0, 1.0, 155.0, 1.0), "the wire is off");
        assertNull(TurretGuard.calibrate(-155.0, Double.NaN, 1.0, 155.0, 1.0));
    }
}
