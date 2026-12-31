package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

/** Hood Sweep, unchanged, on the V2 sim: 0 to 1 slowly, back to where the robot keeps it and hold; A restarts, B pauses. */
class HoodSweepSimTest {

    private static final int INIT = 10;

    /** The hood servo and the gate's, each tick. */
    private static List<double[]> run(int ticks, OpModeRunnerPads pads) {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        sim.hood.setPosition(0.3);   // not where it starts, so a move in INIT shows
        List<double[]> out = new ArrayList<>();
        OpModeRunner.forTeamClass("org.firstinspires.ftc.teamcode.opmodes.HoodSweep", sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .initLoopTicks(INIT)
                .activeTicks(ticks)
                .gamepads((p, t, g1, g2) -> {
                    if (p != OpModePhase.ACTIVE) return;
                    g1.a = pads.a(t);
                    g1.b = pads.b(t);
                })
                .eachTick(dt -> out.add(new double[] {sim.hood.getPosition(), sim.gate.getPosition()}))
                .run();
        return out;
    }

    private interface OpModeRunnerPads {
        boolean a(int t);
        boolean b(int t);
    }

    private static OpModeRunnerPads pads(int a, int b1, int b2) {
        return new OpModeRunnerPads() {
            @Override public boolean a(int t) { return t == a; }
            @Override public boolean b(int t) { return t == b1 || t == b2; }
        };
    }

    @Test
    void sweepsUpSlowlyThenHoldsTheMeshPosition() {
        List<double[]> s = run(1600, pads(-1, -1, -1));   // 32 s
        for (int i = 0; i < INIT - 1; i++) assertEquals(0.3, s.get(i)[0], 1e-9, "nothing moves in INIT");
        assertEquals(0.0, s.get(INIT + 50)[0], 1e-9, "held at 0 first");
        assertEquals(0.5, s.get(INIT + 400)[0], 0.01, "halfway at 8 s");
        assertEquals(1.0, s.get(INIT + 740)[0], 1e-9, "held at 1");
        for (int i = INIT + 6; i < s.size() - 1; i++) {
            assertTrue(Math.abs(s.get(i)[0] - s.get(i - 1)[0]) < 0.003, "no jump, tick " + i);
        }
        for (int i = INIT + 1410; i < INIT + 1590; i++) assertEquals(0.0, s.get(i)[0], 1e-9, "holds the robot's lowest to mesh, tick " + i);
        for (double[] t : s) assertEquals(s.get(0)[1], t[1], 1e-9, "only the hood servo is driven");
    }

    @Test
    void bPausesAndAStartsAgain() {
        List<double[]> s = run(700, pads(600, 300, 500));
        assertTrue(s.get(INIT + 310)[0] > 0.2, "part way: " + s.get(INIT + 310)[0]);
        assertEquals(s.get(INIT + 310)[0], s.get(INIT + 490)[0], 1e-9, "paused");
        assertTrue(s.get(INIT + 560)[0] > s.get(INIT + 490)[0] + 0.05, "B again carries on from there");
        assertEquals(0.0, s.get(INIT + 650)[0], 1e-9, "A goes back to 0");
    }
}
