package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.horizon36596.simloop.fakehardware.FakeMotor;
import org.junit.jupiter.api.Test;

/** Bang-bang: full power far below the target, none far above, the PIDF in between. */
class ShooterBangBangTest {

    static final double RPM_PER_TPS = 60.0 / 28.0;
    /** The encoder's speed, set by the test. */
    private double rpm;
    private final FakeMotor motor = new FakeMotor(2800, 3.0, 28) {
        @Override public double getVelocity() { return rpm / RPM_PER_TPS; }
    };

    private ShooterController shooter(double band, double target) {
        ShooterController.Config c = new ShooterController.Config();
        c.label = "test";
        c.ticksPerRev = 28;
        c.kP = 0.0001;               // gentle: alone it could not reach full power
        c.kF = 1.0;
        c.rpmFilterAlpha = 1.0;
        c.powerSmoothingAlpha = 0.5; // so a smoothed jump would show
        c.targetRpm = target;
        c.rpmTolerance = 50;
        c.ffReferenceVoltage = 11.0; // the controller's voltage with no sensor
        c.ffReferenceMaxTicksPerSec = 2800;
        c.bangBangRpm = band;
        c.bangBangMinTargetRpm = 1000;
        ShooterController s = new ShooterController(c, motor, null, null);
        s.setShooterOn(true);
        return s;
    }

    private double powerAt(ShooterController s, double measuredRpm) {
        rpm = measuredRpm;
        s.update();
        return motor.getPower();
    }

    @Test
    void fullPowerFarBelowNoneFarAboveAndThePidfBetween() {
        ShooterController s = shooter(100, 3000);
        assertEquals(1.0, powerAt(s, 2000), 0.0, "far below: full power in one loop");
        assertTrue(s.isBangBang());
        assertEquals(0.5 + 0.0001 * 50, powerAt(s, 2950), 1e-9, "inside: the PIDF at once, no tail of full power");
        assertFalse(s.isBangBang());
        assertEquals(1.0, powerAt(s, 2850), 0.0, "a shot's dip: full power again");
        assertEquals(0.0, powerAt(s, 3150), 0.0, "far above: none, and never reverse");
        s.setShooterOn(false);
        for (int i = 0; i < 20; i++) powerAt(s, 2000);
        assertEquals(0.0, motor.getPower(), 0.0, "switched off is off");
    }

    @Test
    void offAtTheIdleAndWithABandOfZero() {
        ShooterController idle = shooter(100, 500);
        powerAt(idle, 0);
        assertFalse(idle.isBangBang(), "the 500 idle never gets full power");
        assertTrue(motor.getPower() < 0.2, "gentle at the idle: " + motor.getPower());
        ShooterController off = shooter(0, 3000);
        powerAt(off, 0);
        assertFalse(off.isBangBang(), "a band of 0 is off");
    }
}
