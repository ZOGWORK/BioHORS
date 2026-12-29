package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.horizon36596.simloop.fakehardware.FakeServo;
import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.junit.jupiter.api.Test;

import java.util.Random;

/** The gate's, hood's and flower bar's smooth moves. */
class ProfiledServoTest {

    private final FakeTimer clock = new FakeTimer();
    private final FakeServo left = new FakeServo(), right = new FakeServo();

    private ProfiledServo servo(double speed, double accel) {
        return new ProfiledServo(() -> speed, () -> accel, SimElapsedTime.factory(clock), left, right);
    }

    @Test
    void theFirstMoveIsWholeAndTheNextIsSmooth() {
        ProfiledServo s = servo(2.0, 10.0);
        s.setPosition(1.0);
        assertEquals(1.0, left.getPosition(), 0.0, "nowhere known to start from");
        clock.advance(0.02);
        s.setPosition(0.0);
        assertEquals(1.0 - 10.0 * 0.02 * 0.02, left.getPosition(), 1e-9, "one loop of speeding up");
        assertEquals(left.getPosition(), right.getPosition(), 0.0, "both servos together");
        s.finishMove();
        assertEquals(0.0, left.getPosition(), 0.0);
    }

    /** Uneven loops and goals that change mid-move: never too fast, never too sharp, always arrives. */
    @Test
    void unevenLoopsAndNewGoalsStaySmoothAndArrive() {
        Random random = new Random(1);
        ProfiledServo s = servo(2.0, 10.0);
        s.setPosition(0.5);
        for (int move = 0; move < 200; move++) {
            double goal = random.nextDouble();
            s.setPosition(goal);
            double seconds = random.nextBoolean() ? 1.5 : 0.1;
            double from = left.getPosition();
            for (double t = 0.0; t < seconds; ) {
                double dt = 0.004 + 0.04 * random.nextDouble();
                clock.advance(dt);
                t += dt;
                double before = left.getPosition();
                s.update();
                assertTrue(Math.abs(left.getPosition() - before) <= 2.0 * dt + 1e-6, "no faster than the top speed: " + (left.getPosition() - before) + " in " + dt);
                if (seconds > 1.0 && t > 1.2) assertEquals(goal, left.getPosition(), 0.0, "arrived and still, move " + move + " from " + from);
            }
        }
    }

    /** The real gate's numbers: open in about a quarter of a second. */
    @Test
    void theGateIsOpenInAQuarterOfASecond() {
        ProfiledServo s = servo(V2Constants.GATE_MAX_SPEED, V2Constants.GATE_MAX_ACCEL);
        s.setPosition(V2Constants.GATE_CLOSED);
        s.setPosition(V2Constants.GATE_OPEN);
        double t = 0.0;
        while (left.getPosition() != V2Constants.GATE_OPEN && t < 2.0) {
            clock.advance(0.01);
            t += 0.01;
            s.update();
        }
        assertEquals(0.26, t, 0.04);
    }
}
