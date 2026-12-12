package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.horizon36596.simloop.fakehardware.FakeMotor;
import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * IntakeCurrentSensor against a fake intake motor whose current comes from SimLoop's DC motor
 * model (it rises as the rollers are loaded). Calibrated the way the team will on the robot: read
 * the empty and full currents, and put them in V2Constants.
 */
class IntakeCurrentSensorTest {

    static final double TICK = 0.02;
    static final double MAX_TICKS_PER_S = 2800.0;   // PLACEHOLDER (as BioHorsSim's intake)
    static final double RESPONSE_PER_S = 8.0;       // PLACEHOLDER (as BioHorsSim's intake)
    /** Load four stacked pollen put on the rollers, fraction of motor torque. PLACEHOLDER. */
    static final double FULL_LOAD = 0.25;

    private final FakeTimer clock = new FakeTimer();
    private final double savedEmpty = V2Constants.INTAKE_EMPTY_AMPS;
    private final double savedFull = V2Constants.INTAKE_FULL_AMPS;

    @BeforeEach
    void calibrate() {
        V2Constants.INTAKE_EMPTY_AMPS = steadyAmps(0.0);
        V2Constants.INTAKE_FULL_AMPS = steadyAmps(FULL_LOAD);
        assertTrue(V2Constants.INTAKE_FULL_AMPS > V2Constants.INTAKE_EMPTY_AMPS + 0.1,
                "a loaded intake must draw clearly more current, or this test proves nothing");
    }

    @AfterEach
    void restore() {
        V2Constants.INTAKE_EMPTY_AMPS = savedEmpty;
        V2Constants.INTAKE_FULL_AMPS = savedFull;
    }

    private static double steadyAmps(double load) {
        FakeMotor m = new FakeMotor(MAX_TICKS_PER_S, RESPONSE_PER_S);
        m.setPower(1.0);
        m.setExternalTorqueFraction(-load);
        for (int i = 0; i < 100; i++) m.update(TICK);
        return m.getCurrent(CurrentUnit.AMPS);
    }

    private final FakeMotor intake = new FakeMotor(MAX_TICKS_PER_S, RESPONSE_PER_S);

    private IntakeCurrentSensor sensor() {
        return new IntakeCurrentSensor(intake, SimElapsedTime.factory(clock));
    }

    /** Runs for seconds; returns true if the sensor said FULL on any tick. */
    private boolean run(IntakeCurrentSensor s, double power, double load, double seconds) {
        intake.setPower(power);
        intake.setExternalTorqueFraction(-load);
        boolean everFull = false;
        for (double t = 0; t < seconds; t += TICK) {
            intake.update(TICK);
            clock.advance(TICK);
            s.update(power);
            everFull |= s.isFull();
        }
        return everFull;
    }

    @Test
    void repeatedControlLoopsDoNotRepeatTheCurrentTransaction() {
        final int[] reads = {0};
        FakeMotor counting = new FakeMotor(MAX_TICKS_PER_S, RESPONSE_PER_S) {
            @Override public double getCurrent(CurrentUnit unit) { reads[0]++; return super.getCurrent(unit); }
        };
        IntakeCurrentSensor sensor = new IntakeCurrentSensor(counting, SimElapsedTime.factory(clock));
        sensor.update(1.0);
        for (int i=0; i<40; i++) { clock.advance(0.001); sensor.update(1.0); }
        org.junit.jupiter.api.Assertions.assertEquals(1, reads[0], "one request during the first 40 ms");
        clock.advance(0.02); sensor.update(1.0);
        org.junit.jupiter.api.Assertions.assertEquals(2, reads[0], "refresh once the sample interval expires");
    }

    @Test
    void anEmptyIntakeIsNeverFullEvenWhileStartingFromRest() {
        IntakeCurrentSensor s = sensor();
        assertFalse(run(s, 1.0, 0.0, 1.5), "the start-up current must not read as a full hopper");
        assertTrue(s.hasReading());
    }

    @Test
    void fourPollenPressingOnTheRollersReadsFull() {
        IntakeCurrentSensor s = sensor();
        run(s, 1.0, 0.0, 1.0);
        assertFalse(s.isFull());
        run(s, 1.0, FULL_LOAD, 1.0);
        assertTrue(s.isFull());
    }

    @Test
    void ejectingForgetsAndFiringEmpties() {
        IntakeCurrentSensor s = sensor();
        run(s, 1.0, FULL_LOAD, 1.5);
        assertTrue(s.isFull());
        run(s, -1.0, 0.0, 0.1);
        assertFalse(s.hasReading(), "after ejecting it no longer knows");
        run(s, 1.0, FULL_LOAD, 1.5);
        s.emptied();
        assertFalse(s.isFull());
    }
}
