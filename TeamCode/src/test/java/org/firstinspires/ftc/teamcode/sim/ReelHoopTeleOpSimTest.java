package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * Reel Hoop Teleop, unchanged, on the V2 sim: the shooter starts at 2500 rpm and moves 10 a dpad
 * press and 100 a bumper press; B toggles the gate; the lights cycle yellow, green, purple only
 * while the gate is open; the right trigger runs the intake; holding Y opens the gate and feeds.
 */
class ReelHoopTeleOpSimTest {

    // The goBILDA light chart and the gate's open position, written out on purpose (not read from
    // V2Constants), as in SystemsCheckSimTest.
    static final double YELLOW = 0.388, GREEN = 0.5, PURPLE = 0.722;
    static final double GATE_OPEN = 0.72;

    // Script, in active ticks (0.02 s each). A sample can sit a tick off a button edge, so the
    // assertions keep two ticks clear of each edge.
    static final int UP_1 = 150, UP_2 = 155, UP_3 = 160, DOWN_1 = 165, BIG_UP = 170;
    static final int B_OPEN = 400, B_SHUT = 480;
    static final int RT_FROM = 500, RT_TO = 540;
    static final int Y_FROM = 560, Y_TO = 600;
    static final int ACTIVE = 650;

    /** Per active tick: gate, light, intake power, transfer power, turret deg, shooter rpm. */
    private static List<double[]> ticks;
    private static List<List<String>> screens;

    private static void run() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        sim.battery.setVoltage(13.0);
        List<double[]> t = new ArrayList<>();
        OpModeRunResult result = OpModeRunner.forTeamClass("org.firstinspires.ftc.teamcode.teleop.ReelHoopTeleOp", sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .initLoopTicks(5)
                .activeTicks(ACTIVE)
                .gamepads((p, k, g1, g2) -> {
                    if (p != OpModePhase.ACTIVE) return;
                    g1.dpad_up = k == UP_1 || k == UP_2 || k == UP_3;
                    g1.dpad_down = k == DOWN_1;
                    g1.right_bumper = k == BIG_UP;
                    g1.b = k == B_OPEN || k == B_SHUT;
                    g1.right_trigger = k >= RT_FROM && k < RT_TO ? 1.0f : 0.0f;
                    g1.y = k >= Y_FROM && k < Y_TO;
                })
                .eachTick(dt -> {
                    sim.step(dt);
                    t.add(new double[] {sim.gate.getPosition(), sim.light.getPosition(), sim.intake.getPower(),
                            sim.transfer.getPower(), sim.turretDeg(), sim.shooterRpm()});
                })
                .run();
        ticks = t.subList(t.size() - ACTIVE, t.size());
        screens = result.telemetry().transmissions();
    }

    private static double[] at(int k) {
        if (ticks == null) run();
        return ticks.get(k);
    }

    private static String screenWith(String text) {
        if (ticks == null) run();
        for (List<String> s : screens) {
            String all = String.join("\n", s);
            if (all.contains(text)) return all;
        }
        return null;
    }

    @Test
    void theShooterStartsAt2500AndStepsByTenAndAHundred() {
        assertEquals(2500.0, at(UP_1 - 5)[5], 40.0, "spun up to 2500 before any press: " + at(UP_1 - 5)[5]);
        // +10 +10 +10 -10 +100 = 2620.
        assertTrue(screenWith("Shooter 2620 rpm") != null, "the screen shows the new target");
        assertTrue(screenWith("Shooter 2630 rpm") == null, "a held press counts once: no 2630");
        assertEquals(2620.0, at(B_OPEN - 1)[5], 40.0, "the shooter follows to 2620: " + at(B_OPEN - 1)[5]);
    }

    @Test
    void bTogglesTheGateAndTheLightsCycleOnlyWhileItIsOpen() {
        for (int k = 0; k < B_OPEN - 2; k++) {
            assertTrue(Math.abs(at(k)[0] - GATE_OPEN) > 1e-9, "the gate is shut before B, tick " + k);
            assertEquals(PURPLE, at(k)[1], 1e-9, "purple with the gate shut, tick " + k);
        }
        assertTrue(at(B_OPEN + 2)[0] > 0.0, "B sets the gate opening at once");
        assertEquals(GATE_OPEN, at(B_OPEN + 20)[0], 1e-9, "and it is open within 0.4 s");
        assertEquals(GATE_OPEN, at(B_SHUT - 2)[0], 1e-9, "the gate stays open between presses");
        // The show, in order, starting from yellow: yellow, green, purple, yellow ...
        List<Double> seen = new ArrayList<>();
        for (int k = B_OPEN + 2; k < B_SHUT - 2; k++) {
            double c = at(k)[1];
            if (seen.isEmpty() || seen.get(seen.size() - 1) != c) seen.add(c);
        }
        assertTrue(seen.size() >= 4, "the colours change while open: " + seen);
        double[] order = {YELLOW, GREEN, PURPLE};
        for (int i = 0; i < seen.size(); i++) {
            assertEquals(order[i % 3], seen.get(i), 1e-9, "colour " + i + " of the show: " + seen);
        }
        assertTrue(Math.abs(at(B_SHUT + 2)[0] - GATE_OPEN) > 1e-9, "the second B shut the gate");
        for (int k = B_SHUT + 2; k < Y_FROM - 2; k++) {
            assertEquals(PURPLE, at(k)[1], 1e-9, "purple again once shut, tick " + k);
        }
    }

    @Test
    void theRightTriggerRunsTheIntakeWithTheGateShut() {
        assertEquals(0.0, at(RT_FROM - 2)[2], 1e-9, "the intake is off before the trigger");
        assertTrue(at(RT_FROM + 5)[2] > 0.5, "the intake runs on the trigger: " + at(RT_FROM + 5)[2]);
        assertTrue(at(RT_FROM + 5)[3] > 0.5, "and the transfer: " + at(RT_FROM + 5)[3]);
        assertTrue(Math.abs(at(RT_FROM + 5)[0] - GATE_OPEN) > 1e-9, "the trigger does not open the gate");
        assertEquals(0.0, at(RT_TO + 2)[2], 1e-9, "the intake stops when the trigger is let go");
    }

    @Test
    void holdingYOpensTheGateAndFeedsThenLettingGoShutsIt() {
        assertTrue(at(Y_FROM + 2)[0] > 0.0, "Y sets the gate opening at once");
        assertEquals(GATE_OPEN, at(Y_FROM + 20)[0], 1e-9, "and it is open within 0.4 s");
        assertEquals(0.9, at(Y_FROM + 2)[2], 1e-9, "Y feeds the intake at the volley feed, 0.9");
        assertEquals(1.0, at(Y_FROM + 2)[3], 1e-9, "and the transfer");
        assertEquals(YELLOW, at(Y_FROM + 2)[1], 1e-9, "the show starts from yellow when Y opens the gate");
        assertTrue(Math.abs(at(Y_TO + 2)[0] - GATE_OPEN) > 1e-9, "letting go of Y shuts the gate (B left it shut)");
        assertEquals(0.0, at(Y_TO + 2)[2], 1e-9, "and stops the feed");
    }

    @Test
    void theTurretStaysForward() {
        for (int k = 0; k < ACTIVE; k++) assertEquals(0.0, at(k)[4], 1.0, "turret forward, tick " + k);
    }
}
