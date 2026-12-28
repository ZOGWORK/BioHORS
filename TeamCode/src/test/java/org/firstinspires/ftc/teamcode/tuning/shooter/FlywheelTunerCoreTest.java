package org.firstinspires.ftc.teamcode.tuning.shooter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.horizon36596.simloop.fakehardware.FakeMotor;
import org.junit.jupiter.api.Test;

/** The tuner core driven directly (no OpMode): a FakeMotor flywheel, a host on a fake clock. */
class FlywheelTunerCoreTest {

    /** A host that steps the FakeMotor 20 ms a loop and says stop after {@code stopAfter} loops. */
    static final class TestHost implements FlywheelTunerCore.Host {
        final FakeMotor motor;
        final int stopAfter;
        int loops = 0;
        double t = 0.0;

        TestHost(FakeMotor motor, int stopAfter) {
            this.motor = motor;
            this.stopAfter = stopAfter;
        }

        @Override public boolean keepGoing() { return loops < stopAfter; }
        @Override public void loop(FlywheelTunerCore core) { motor.update(0.02); t += 0.02; loops++; }
        @Override public double seconds() { return t; }
        @Override public double volts() { return 12.0; }
    }

    @Test
    void anAbortMidTrialStopsRecordingAndCutsThePower() {
        // The V2 sim flywheel's numbers (BioHorsV2Sim: 1889.1 ticks/s top speed CALIBRATED FROM ROBOT,
        // 3 /s response PLACEHOLDER, 28 ticks/rev SPEC).
        FakeMotor motor = new FakeMotor(1889.1, 3.0, 28.0);
        // Stop inside the kP search: the sweep is under 10 s, so 800 loops (16 s) is in a recording trial.
        TestHost host = new TestHost(motor, 800);
        FlywheelTunerCore core = new FlywheelTunerCore(motor, FlywheelTunerCore.copy(MechanismConstants.V2_SHOOTER), host, "V2_SHOOTER");
        FlywheelTunerCore.Result r = core.autoTune("test");
        assertTrue(r.aborted, "the host said stop: aborted");
        assertTrue(r.failure.contains("kP search"), "it was in a trial: " + r.failure);
        assertFalse(core.isRecording(), "no trial left recording after the abort");
        assertEquals(0.0, motor.getPower(), 1e-9, "power off after the abort");
        // Manual mode afterwards still works and records nothing.
        core.hold(1000.0);
        for (int i = 0; i < 10; i++) core.step();
        assertFalse(core.isRecording(), "manual mode does not record");
    }

    /** MAX_TUNE_S ends the tune in the middle of whatever it is doing: a FAIL, the power off. */
    @Test
    void theTuneEndsAtItsTimeLimit() {
        double was = TunerSettings.MAX_TUNE_S;
        TunerSettings.MAX_TUNE_S = 16.0;   // inside the kP search
        try {
            FakeMotor motor = new FakeMotor(1889.1, 3.0, 28.0);
            FlywheelTunerCore core = new FlywheelTunerCore(motor, FlywheelTunerCore.copy(MechanismConstants.V2_SHOOTER),
                    new TestHost(motor, 100000), "V2_SHOOTER");
            FlywheelTunerCore.Result r = core.autoTune("test");
            assertFalse(r.pass || r.aborted, "a failure, not a pass or an abort");
            assertTrue(r.failure.contains("not done in 16 s"), "it says why: " + r.failure);
            assertEquals(16.0, r.tookS, 0.05, "it stopped at the limit");
            assertEquals(0.0, motor.getPower(), 1e-9, "power off");
            assertFalse(core.isRecording(), "no trial left recording");
        } finally {
            TunerSettings.MAX_TUNE_S = was;
        }
    }

    /** A dead encoder (no counts while the motor runs, as on the robot 2026-12-12): the
     *  tune fails in the sweep and says to check the encoder cable, with the power off. */
    @Test
    void aDeadEncoderFailsTheSweepAndSaysToCheckTheCable() {
        FakeMotor motor = new FakeMotor(1889.1, 3.0, 28.0) {
            @Override public int getCurrentPosition() { return 0; }
            @Override public double getVelocity() { return 0.0; }   // the hub times the same counts
        };
        TestHost host = new TestHost(motor, 100000);
        FlywheelTunerCore core = new FlywheelTunerCore(motor, FlywheelTunerCore.copy(MechanismConstants.V2_SHOOTER), host, "V2_SHOOTER");
        FlywheelTunerCore.Result r = core.autoTune("test");
        assertFalse(r.pass, "no pass on a dead encoder");
        assertFalse(r.aborted, "a failure, not an abort");
        assertTrue(r.failure != null && r.failure.contains("encoder cable"), "says to check the cable: " + r.failure);
        assertEquals(0.0, motor.getPower(), 1e-9, "power off after the failure");
    }
}
