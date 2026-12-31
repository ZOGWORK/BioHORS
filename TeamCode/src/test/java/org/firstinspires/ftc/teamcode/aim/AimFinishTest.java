package org.firstinspires.ftc.teamcode.aim;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * MANUAL's auto-aim on a robot whose wheels stick: it must end lined up, from either side, and stay still there.
 * The turning model here is made up (its friction, lag and top speed are varied, not measured).
 */
class AimFinishTest {

    private static final double DT_S = 0.02;

    /** Turns from startDeg off for 3 s. Returns {final error, furthest past the target, turn in the last 0.5 s}, deg. */
    private static double[] turn(boolean finish, double startDeg, double stick, double lagS, double topRadPerS) {
        AimController aim = new AimController();
        double heading = Math.toRadians(-startDeg), rate = 0, past = 0, before = 0;
        for (int i = 0; i < 150; i++) {
            if (i == 125) before = heading;
            double ccw = -(finish ? aim.finishTurnCommand(0, 0, heading, 0, 0, 50, 0, i * DT_S)
                    : aim.yawCommand(0, 0, heading, 50, 0));
            // Stuck until the power beats the friction; moving, the friction takes a little less.
            double drive = Math.abs(rate) < 0.02 && Math.abs(ccw) < stick ? 0
                    : Math.signum(ccw) * Math.max(0, Math.abs(ccw) - 0.7 * stick);
            rate += (drive * topRadPerS - rate) * DT_S / lagS;
            if (drive == 0 && Math.abs(rate) < 0.05) rate = 0;
            heading += rate * DT_S;
            past = Math.max(past, Math.signum(startDeg) * heading);
        }
        return new double[] {Math.abs(Math.toDegrees(heading)), Math.toDegrees(past), Math.abs(Math.toDegrees(heading - before))};
    }

    @Test
    void itEndsLinedUpWhateverTheFriction() {
        for (double start : new double[] {-170, -60, -10, -3, 3, 10, 60, 170}) {
            for (double stick : new double[] {0.0, 0.08, 0.15, 0.22}) {
                for (double lag : new double[] {0.08, 0.15, 0.22}) {
                    for (double top : new double[] {4, 7}) {
                        double[] r = turn(true, start, stick, lag, top);
                        String at = String.format("from %.0f deg, stick %.2f, lag %.2f, top %.0f: ends %.2f, past %.1f, last turn %.2f",
                                start, stick, lag, top, r[0], r[1], r[2]);
                        assertTrue(r[0] <= 1.0, at);
                        assertTrue(r[1] <= 6.0, at);
                        assertTrue(r[2] <= 1.0, "still at the end: " + at);
                    }
                }
            }
        }
    }

    /** The old command on the same model stops 2 deg off or more, as the robot did: so the model shows the fault. */
    @Test
    void theOldCommandStopsShort() {
        assertTrue(turn(false, 60, 0.15, 0.15, 5)[0] >= 1.5, "ends " + turn(false, 60, 0.15, 0.15, 5)[0]);
    }
}
