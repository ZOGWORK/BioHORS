package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** PollenStack fed the robot's own readings (Pollen Load Tuner, 2026-12-12, pollen-1062224781.csv). */
class PollenStackTest {

    /** {battery V, transfer ticks/s, intake A}: the means for 0 to 4 pollen, both motors at full power. */
    private static final double[][] REAL = {
            {12.78, 2312, 0.94}, {12.56, 1801, 0.95}, {12.38, 1443, 0.98}, {12.24, 1367, 1.54}, {11.50, 797, 4.47}};

    private final FakeTimer clock = new FakeTimer();
    private final PollenStack stack = new PollenStack(SimElapsedTime.factory(clock));

    private final boolean savedSaver = V2Constants.TRANSFER_SAVER_ENABLED;

    @BeforeEach
    void saverOn() {
        V2Constants.TRANSFER_SAVER_ENABLED = true;   // off on the robot
    }

    @AfterEach
    void restore() {
        V2Constants.TRANSFER_SAVER_ENABLED = savedSaver;
    }

    /** Collects for seconds with this many aboard, the transfer at the power the stack asks for. */
    private void collect(int pollen, double seconds) {
        for (double t = 0; t < seconds; t += 0.02) {
            clock.advance(0.02);
            double p = stack.transferCollectPower();
            stack.update(1.0, p, REAL[pollen][1] * p, REAL[pollen][0], REAL[pollen][2]);
        }
    }

    @Test
    void theRealReadingsGiveFullThenTwentyPercentThenOff() {
        collect(0, 2.0);
        assertEquals(1.0, stack.transferCollectPower(), 1e-9, "empty");
        collect(1, 2.0);
        assertEquals(1.0, stack.transferCollectPower(), 1e-9, "1 pollen still needs pulling up");
        collect(2, 2.0);
        assertEquals(2, stack.atLeast());
        assertEquals(0.2, stack.transferCollectPower(), 1e-9, "2 pollen");
        collect(3, 2.0);
        assertEquals(3, stack.atLeast());
        assertEquals(0.0, stack.transferCollectPower(), 1e-9, "3 pollen");
        collect(4, 2.0);
        assertEquals(0.0, stack.transferCollectPower(), 1e-9, "and the 4th");
        stack.emptied();
        assertEquals(1.0, stack.transferCollectPower(), 1e-9, "fired: full power again");
    }

    /** A lower battery slows an empty or one-pollen transfer too: that is not a second pollen. */
    @Test
    void aLowBatteryIsNotAPollen() {
        for (int pollen = 0; pollen <= 1; pollen++) {
            for (int i = 0; i < 100; i++) {
                clock.advance(0.02);
                stack.update(1.0, 1.0, REAL[pollen][1] * 10.5 / REAL[pollen][0], 10.5, REAL[pollen][2]);
            }
            assertEquals(0, stack.atLeast(), pollen + " pollen at 10.5 V");
        }
    }

    @Test
    void aPollenPassingThroughOrTheMotorsStartingIsNotACount() {
        collect(4, 0.3);      // the first 0.4 s after starting is not read
        assertEquals(0, stack.atLeast());
        collect(0, 1.0);
        collect(2, 0.2);      // under STACK_HOLD_S
        collect(0, 1.0);
        assertEquals(0, stack.atLeast());
    }

    @Test
    void runningOutwardStartsAgainAndTheSwitchTurnsItOff() {
        collect(3, 2.0);
        assertEquals(3, stack.atLeast());
        V2Constants.TRANSFER_SAVER_ENABLED = false;
        assertEquals(1.0, stack.transferCollectPower(), 1e-9, "switched off: full power whatever is aboard");
        V2Constants.TRANSFER_SAVER_ENABLED = true;
        stack.update(-1.0, -0.9, -2000, 12, 1);
        assertEquals(0, stack.atLeast(), "thrown out");
    }
}
