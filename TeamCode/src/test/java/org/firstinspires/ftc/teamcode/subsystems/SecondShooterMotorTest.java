package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.horizon36596.simloop.fakehardware.FakeMotor;
import org.junit.jupiter.api.Test;

/** The shooter's second motor copies the first, and is cut when the two fight over the wheel. */
class SecondShooterMotorTest {

    private static final double DT = 0.02;

    /** Two motors joined by one wheel: each reads the wheel's speed through its own direction. */
    private static final class Wheel {
        double ticksPerS = 0.0;   // + = the launching way
        final Shaft first = new Shaft(1.0), second = new Shaft(-1.0);   // facing opposite ways

        /** A motor whose shaft turns with the wheel; mount: which way it faces. */
        final class Shaft extends FakeMotor {
            final double mount;

            Shaft(double mount) {
                super(2800, 3.0, 28);
                this.mount = mount;
            }

            double sign() { return mount * (getDirection() == DcMotorSimple.Direction.REVERSE ? -1.0 : 1.0); }
            @Override public double getVelocity() { return ticksPerS * sign(); }
            double push() { return getPower() * sign(); }
        }

        void step() {
            ticksPerS += ((first.push() + second.push()) / 2.0 * 2800 - ticksPerS) * 3.0 * DT;
        }
    }

    private static SecondShooterMotor run(Wheel w, DcMotorSimple.Direction secondDirection, double power, int loops) {
        w.second.setDirection(secondDirection);
        SecondShooterMotor s = new SecondShooterMotor(w.first, w.second);
        for (int i = 0; i < loops; i++) {
            w.first.setPower(power);
            s.update(power, DT);
            w.step();
        }
        return s;
    }

    @Test
    void theRightWayRoundBothDriveAllTheWay() {
        Wheel w = new Wheel();
        SecondShooterMotor s = run(w, DcMotorSimple.Direction.REVERSE, 0.8, 200);
        assertFalse(s.fault());
        assertEquals(0.8, w.second.getPower(), 1e-9);
        assertEquals(0.8 * 2800, w.ticksPerS, 5, "both push the wheel");
    }

    /** From rest, equal and opposite: the wheel is held still, and the second motor lets go in time. */
    @Test
    void theWrongWayRoundItIsCutBeforeTheFirstMotorsOwnCheck() {
        Wheel w = new Wheel();
        int loops = (int) Math.ceil(SecondShooterMotor.FIGHT_S / DT) + 1;
        assertTrue(loops * DT < MechanismConstants.SHOOTER_ENCODER_DEAD_S, "sooner than the encoder check");
        SecondShooterMotor s = run(w, DcMotorSimple.Direction.FORWARD, 0.8, loops);
        assertTrue(s.fault(), "fighting is seen");
        assertEquals(0.0, w.second.getPower(), 1e-9, "and the second motor is off");
    }

    /** The wheel already turning: the encoders disagree. */
    @Test
    void oppositeEncodersOnASpinningWheelCutIt() {
        Wheel w = new Wheel();
        w.ticksPerS = 1500;
        SecondShooterMotor s = run(w, DcMotorSimple.Direction.FORWARD, 0.8, 14);
        assertTrue(s.fault());
        for (int i = 0; i < 50; i++) s.update(0.8, DT);
        assertEquals(0.0, w.second.getPower(), 1e-9, "it stays off");
    }

    /** Idling low or coasting to a stop is not a fight. */
    @Test
    void aStoppedOrIdlingWheelIsNotAFight() {
        Wheel w = new Wheel();
        assertFalse(run(w, DcMotorSimple.Direction.REVERSE, 0.0, 100).fault());
        assertFalse(run(w, DcMotorSimple.Direction.REVERSE, 0.17, 100).fault());
    }

    /** The first loop after a long INIT has a long dt and a wheel still at rest: not a fight. */
    @Test
    void oneLongLoopAtTheStartIsNotAFight() {
        Wheel w = new Wheel();
        w.second.setDirection(DcMotorSimple.Direction.REVERSE);
        SecondShooterMotor s = new SecondShooterMotor(w.first, w.second);
        s.update(0.8, 5.0);
        assertFalse(s.fault());
        assertEquals(0.8, w.second.getPower(), 1e-9);
    }
}
