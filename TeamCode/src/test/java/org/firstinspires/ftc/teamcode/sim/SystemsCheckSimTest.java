package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;

/**
 * The Systems Check OpMode, unchanged, on the V2 sim: a healthy robot finishes ALL OK, and a dead
 * encoder (the motor turns, its encoder reads nothing) is reported as "!!" on the right line.
 */
class SystemsCheckSimTest {

    static final int ACTIVE_TICKS = 1300;   // 26 s; the whole check takes about 21 s
    // The goBILDA light chart, written out here on purpose (not read from V2Constants).
    static final double RED = 0.277, GREEN = 0.5, BLUE = 0.611, PURPLE = 0.722, WHITE = 1.0;
    static final double GATE_OPEN = 0.72;

    /** The last Driver Hub screen, and per tick: gate, light chain, turret deg, shooter rpm. */
    static final class Run {
        final List<String> lastScreen;
        final List<double[]> ticks;
        Run(List<String> lastScreen, List<double[]> ticks) { this.lastScreen = lastScreen; this.ticks = ticks; }
        String screen() { return String.join("\n", lastScreen); }
        List<double[]> ticks() { return ticks; }
    }

    @Test
    void aHealthyRobotFinishesAllOk() {
        Run r = run(sim -> { });
        String all = r.screen();
        assertTrue(all.contains("SYSTEMS CHECK DONE: ALL OK"), all);
        assertTrue(all.contains("OK intake encoder"), all);
        assertTrue(all.contains("OK transfer encoder"), all);
        assertTrue(all.contains("OK shooter:"), all);
        assertTrue(all.contains("WATCH turret"), all);
        // The watched steps really moved: the gate opened, and each colour was shown.
        assertTrue(r.ticks().stream().anyMatch(t -> Math.abs(t[0] - GATE_OPEN) < 1e-9), "the gate opened");
        for (double c : new double[] {RED, GREEN, BLUE, PURPLE}) {
            assertTrue(r.ticks().stream().anyMatch(t -> Math.abs(t[1] - c) < 1e-9),
                    "light chain showed " + c);
        }
        // Four colours only (the team, 2026-12-12): no white in the walk.
        assertTrue(r.ticks().stream().noneMatch(t -> Math.abs(t[1] - WHITE) < 1e-9), "no white");
        assertTrue(r.ticks().stream().anyMatch(t -> t[2] > 80.0), "the turret swung left");
        assertTrue(r.ticks().stream().anyMatch(t -> t[2] < -80.0), "the turret swung right");
        double[] last = r.ticks().get(r.ticks().size() - 1);
        assertEquals(0.0, last[3], 50.0, "the shooter is stopped at the end: " + last[3]);
    }

    @Test
    void aDeadIntakeEncoderIsReported() {
        Run r = run(sim -> sim.intake.setMeasuredShaftSpeedFraction(0.0));
        String all = r.screen();
        assertTrue(all.contains("!! intake encoder"), all);
        assertTrue(all.contains("OK transfer encoder"), "only the intake is blamed: " + all);
        assertTrue(all.contains("SYSTEMS CHECK DONE: 1 PROBLEM"), all);
    }

    @Test
    void aDeadShooterEncoderIsReported() {
        Run r = run(sim -> sim.shooter.setMeasuredShaftSpeedFraction(0.0));
        String all = r.screen();
        assertTrue(all.contains("!! shooter"), all);
        assertTrue(all.contains("OK intake encoder"), "only the shooter is blamed: " + all);
    }

    private static Run run(Consumer<BioHorsV2Sim> breakIt) {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        sim.battery.setVoltage(13.0);   // a charged battery: the check calls under 12.5 V a problem
        breakIt.accept(sim);
        List<double[]> ticks = new ArrayList<>();
        OpModeRunResult result = OpModeRunner.forTeamClass("org.firstinspires.ftc.teamcode.opmodes.SystemsCheck", sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .initLoopTicks(5)
                .activeTicks(ACTIVE_TICKS)
                .eachTick(dt -> {
                    sim.step(dt);
                    ticks.add(new double[] {sim.gate.getPosition(), sim.light.getPosition(), sim.turretDeg(), sim.shooterRpm()});
                })
                .run();
        List<List<String>> screens = result.telemetry().transmissions();
        return new Run(screens.get(screens.size() - 1), ticks);
    }
}
