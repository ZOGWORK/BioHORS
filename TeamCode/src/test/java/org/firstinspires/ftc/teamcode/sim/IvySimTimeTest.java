package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.Test;

/**
 * Ivy (Pedro Pathing's command library) under SimLoop's OpModeRunner: with the Pedro packages in
 * teamPackages (SimClockLoader.PEDRO_PATHING covers com.pedropathing.ivy), Ivy's own timer
 * (Commands.waitMs reads System.currentTimeMillis) runs on sim time, and every run gets a fresh
 * copy of Ivy's static Scheduler. The commands package and every Ivy OpMode depend on both.
 */
class IvySimTimeTest {

    static final double TICK_S = OpModeRunner.DEFAULT_TICK_SECONDS;
    static final int ACTIVE_TICKS = 50;

    private static void runProbe() {
        OpModeRunner.forTeamClass(IvySimClockProbe.class, new BioHorsV2Sim().hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .keepBlackboard(true)
                .tickSeconds(TICK_S)
                .initLoopTicks(2)
                .activeTicks(ACTIVE_TICKS)
                .run();
    }

    @Test
    void waitMsFinishesOnSimTimeAndEachRunHasAFreshScheduler() {
        OpMode.blackboard.clear();
        runProbe();
        double firedAt = (Double) OpMode.blackboard.get(IvySimClockProbe.FIRED_AT_S);
        // Sim time: 50 ticks are 1 s of sim but a few ms of wall clock, so on the wall clock the
        // 500 ms wait would never end (NaN). The sequence moves on in the loop after the wait ends.
        assertTrue(firedAt >= IvySimClockProbe.WAIT_MS / 1000.0 - 1e-9
                        && firedAt <= IvySimClockProbe.WAIT_MS / 1000.0 + 2 * TICK_S,
                "the 500 ms wait ended at " + firedAt + " s of sim time");
        int leftover = (Integer) OpMode.blackboard.get(IvySimClockProbe.LEFTOVER_TICKS);
        assertTrue(leftover > 0, "the first run's counter ran: " + leftover);

        // The second run: run 1's counter is still in run 1's Scheduler, never cancelled.
        runProbe();
        assertEquals(0, OpMode.blackboard.get(IvySimClockProbe.STALE_TICKS),
                "a command left by the first run ran in the second: the Scheduler is shared between runs");
        firedAt = (Double) OpMode.blackboard.get(IvySimClockProbe.FIRED_AT_S);
        assertTrue(Math.abs(firedAt - IvySimClockProbe.WAIT_MS / 1000.0) <= 2 * TICK_S,
                "second run's wait ended at " + firedAt + " s");
        OpMode.blackboard.clear();
    }
}
