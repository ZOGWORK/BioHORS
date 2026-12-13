package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.tuning.shooter.TunerSettings;
import org.horizon36596.simloop.opmode.GamepadScript;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * The V2 Shooter Tuner OpMode, unchanged, against the V2 sim flywheel with the hub's stepped
 * velocity (whole counts over 50 ms, about 43 rpm a step). The sim's truth: top speed 1889.1
 * ticks/s at 12 V (BioHorsV2Sim, CALIBRATED FROM ROBOT), no friction, a steady battery.
 */
class V2ShooterTunerSimTest {

    static final String TUNER = "org.firstinspires.ftc.teamcode.tuning.V2ShooterTuner";
    static final String STATE = "V2ShooterTuner.state";
    static final String REPORT = "V2ShooterTuner.report";

    /** Runs the tuner for {@code ticks} loops of 20 ms with {@code script} on gamepad1. */
    static List<Double> run(BioHorsV2Sim sim, int ticks, GamepadScript script, List<String> states) {
        List<Double> power = new ArrayList<>();
        OpMode.blackboard.remove(STATE);
        OpMode.blackboard.remove(REPORT);
        lastResult = OpModeRunner.forTeamClass(TUNER, sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .keepBlackboard(true)
                .initLoopTicks(5)
                .activeTicks(ticks)
                .gamepads(script)
                .eachTick(dt -> {
                    sim.step(dt);
                    power.add(sim.shooter.getPower());
                    if (states != null) states.add(String.valueOf(OpMode.blackboard.get(STATE)));
                })
                .run();
        return power;
    }

    /** APPROX, from the robot (see HubVelocityFakeMotor.setPositionReadJitterS). */
    static final double READ_JITTER_S = 0.010;

    static org.horizon36596.simloop.opmode.OpModeRunResult lastResult;

    static boolean telemetrySaid(String text) {
        for (List<String> t : lastResult.telemetry().transmissions()) for (String l : t) if (l.contains(text)) return true;
        return false;
    }

    static boolean pass(String state) {
        return "PASS".equals(state);
    }

    /**
     * The full tune (started by itself at PLAY) passes every speed twice over, finds the sim's true feedforward, and its
     * result then holds 3100 rpm on the sim's TRUE speed (not the tuner's own measurement) with no
     * oscillation; then X holds it with the applied settings.
     */
    @Test
    void theFullTunePassesEverySpeedAndItsSettingsHold3100() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        sim.shooter.setVelocityWindowS(HubVelocityFakeMotor.HUB_VELOCITY_WINDOW_S);
        // ... and its position reads land a few ms off, as on the robot (the tuner's first robot
        // run, 2026-12-12, failed every speed from 1000 up on exactly this).
        sim.shooter.setPositionReadJitterS(READ_JITTER_S, 7);
        List<String> states = new ArrayList<>();
        List<Double> trueRpm = new ArrayList<>();
        final int[] passTick = {-1};
        run(sim, 45000, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            Object st = OpMode.blackboard.get(STATE);
            if (passTick[0] < 0 && pass(String.valueOf(st))) passTick[0] = tick;
            // After the tune: X (spin to the picked speed, 3100, with the tuned settings).
            g1.x = passTick[0] > 0 && tick >= passTick[0] + 50 && tick < passTick[0] + 53;
            trueRpm.add(sim.shooterRpm());
        }, states);
        String report = String.valueOf(OpMode.blackboard.get(REPORT));
        System.out.println(report);
        assertTrue(passTick[0] > 0, "the tune ends with PASS: " + OpMode.blackboard.get(STATE) + "\n" + report);
        System.out.printf("V2 Shooter Tuner (sim): the tune took %.0f s%n", passTick[0] * 0.02);
        assertTrue(report.contains("RESULT: PASS"));
        int passes = 0;
        for (String line : report.split("\n")) if (line.matches("\\s*[0-9]+\\s+[12]\\s.*PASS$")) passes++;
        assertEquals(2 * TunerSettings.SETPOINTS_RPM.length, passes, "every speed passed in both verification runs");
        double maxTps = number(report, "V2_SHOOTER[.]ffReferenceMaxTicksPerSec = ([0-9.]+);");
        // 1 %: the sweep reads position, and the position reads land a few ms off as on the robot
        // (0.5 % before the read jitter; the feedback takes up the rest).
        assertEquals(1889.1, maxTps, 1889.1 * 0.01, "the feedforward finds the sim's top speed");
        assertTrue(number(report, "V2_SHOOTER[.]kS = ([0-9.]+);") < 0.01, "kS is about 0 on a frictionless flywheel");
        assertTrue(report.contains("V2_SHOOTER.gainScheduleRpm = new double[] {500.0, 3120.0};"),
                "the gain schedule has the idle and the shooting speed");
        assertTrue(report.contains("APPLIED LIVE"), "on PASS it is applied live");
        // The X hold with the tuned settings, on the sim's true speed: 2 s to arrive, then 5 s.
        int from = passTick[0] + 150, to = from + 250;
        double sum = 0, lo = Double.MAX_VALUE, hi = 0;
        int in = 0;
        for (int i = from; i < to; i++) {
            double r = trueRpm.get(i);
            sum += r;
            lo = Math.min(lo, r);
            hi = Math.max(hi, r);
            if (Math.abs(r - TunerSettings.TUNE_TARGET_RPM) <= 50.0) in++;
        }
        double mean = sum / (to - from);
        System.out.printf("X hold at the shooting speed (true speed): mean %.1f, %.0f..%.0f, %.0f %% in +-50%n", mean, lo, hi, 100.0 * in / (to - from));
        assertEquals(TunerSettings.TUNE_TARGET_RPM, mean, 15.0, "the tuned settings hold the shooting speed on average (true speed)");
        assertTrue(in >= 0.95 * (to - from), "95 % of the hold within +-50 rpm (true speed): " + 100.0 * in / (to - from));
    }

    /** B during a tune aborts it: the power goes to 0 at once and stays there; nothing applied. */
    @Test
    void bAbortsATuneAndCutsThePower() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        List<String> states = new ArrayList<>();
        List<Double> power = run(sim, 600, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.b = tick >= 300 && tick < 303;
        }, states);
        int init = 5;   // INIT ticks come first in the per-tick lists
        assertTrue(power.get(init + 290) > 0.0, "the tune was running (sweeping) before B");
        assertEquals("aborted", states.get(states.size() - 1), "B aborted the tune");
        for (int i = init + 305; i < power.size(); i++) assertEquals(0.0, power.get(i), 1e-9, "power off after the abort, tick " + i);
        assertTrue(String.valueOf(OpMode.blackboard.get(REPORT)).contains("ABORTED"), "it says so");
    }

    /** X spins to the picked speed and holds it; dpad down picks a lower one; B stops. */
    @Test
    void xHoldsThePickedSpeedDpadPicksAndBStops() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        List<Double> trueRpm = new ArrayList<>();
        List<Double> power = run(sim, 700, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.b = tick >= 2 && tick < 4;                       // abort the tune PLAY started
            g1.x = tick >= 8 && tick < 11;                      // hold 3100 (the default pick)
            g1.dpad_down = tick >= 300 && tick < 303;           // pick 500 (the next speed down)
            g1.b |= tick >= 550 && tick < 553;                  // stop
            trueRpm.add(sim.shooterRpm());
        }, null);
        assertEquals(3100.0, trueRpm.get(290), 100.0, "X: holding 3100");
        assertEquals(500.0, trueRpm.get(540), 50.0, "dpad down: holding 500");
        for (int i = 5 + 560; i < power.size(); i++) assertEquals(0.0, power.get(i), 1e-9, "B: power off, tick " + i);
    }

    /** Under MIN_BATTERY_V at the start, the tune refuses: FAIL, battery named, nothing spun. */
    @Test
    void aLowBatteryRefusesToTune() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        sim.battery.setVoltage(11.0);
        List<Double> power = run(sim, 100, (phase, tick, g1, g2) -> { }, null);
        assertEquals("FAIL", OpMode.blackboard.get(STATE));
        assertTrue(String.valueOf(OpMode.blackboard.get(REPORT)).contains("battery 11.00 V is under 11.50 V"));
        for (double p : power) assertEquals(0.0, p, 1e-9, "nothing spun");
    }

    /** PLAY starts the full tune by itself, with progress and an ETA on screen; B aborts it, A
     *  runs it again, and after an abort the manual controls work (X spins it up). */
    @Test
    void playStartsTheTuneByItselfAndAReRunsIt() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        List<String> states = new ArrayList<>();
        List<Double> trueRpm = new ArrayList<>();
        run(sim, 700, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.b = tick >= 100 && tick < 103;       // abort the tune PLAY started
            g1.x = tick >= 150 && tick < 153;       // manual: hold 3100
            g1.b |= tick >= 400 && tick < 403;      // stop
            g1.a = tick >= 450 && tick < 453;       // run the tune again
            trueRpm.add(sim.shooterRpm());
        }, states);
        int init = 5;
        assertEquals("tuning", states.get(init + 10), "PLAY started the tune with no button");
        assertTrue(telemetrySaid("Progress") && telemetrySaid("left"), "progress and an ETA on screen");
        assertTrue(telemetrySaid("(speed 1 of 4)") || telemetrySaid("feedforward sweep"), "which phase it is on");
        assertEquals("aborted", states.get(init + 120), "B aborted it");
        assertEquals(3100.0, trueRpm.get(390), 150.0, "X holds 3100 after the abort");
        assertEquals("tuning", states.get(init + 500), "A ran it again");
    }

    static double number(String text, String regex) {
        java.util.regex.Matcher m = java.util.regex.Pattern.compile(regex).matcher(text);
        assertTrue(m.find(), "not found: " + regex);
        return Double.parseDouble(m.group(1));
    }
}
