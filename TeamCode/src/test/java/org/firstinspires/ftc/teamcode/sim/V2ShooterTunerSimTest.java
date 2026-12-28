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
        return run(TUNER, sim, ticks, script, states);
    }

    static List<Double> run(String opMode, BioHorsV2Sim sim, int ticks, GamepadScript script, List<String> states) {
        List<Double> power = new ArrayList<>();
        OpMode.blackboard.remove(STATE);
        OpMode.blackboard.remove(REPORT);
        lastResult = OpModeRunner.forTeamClass(opMode, sim.hardwareMap)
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

    /** The team, 2026-12-28: under 2 minutes, never over. */
    static final double MOST_TUNE_S = 120.0;

    /** Runs a full tune, then X (hold the shooting speed with its result), on a hub-like encoder, and
     *  checks the result on the sim's TRUE speed, not the tuner's own measurement. */
    static String tuneAndCheck(String opMode, BioHorsV2Sim sim, String what) {
        sim.shooter.setVelocityWindowS(HubVelocityFakeMotor.HUB_VELOCITY_WINDOW_S);
        // ... and its position reads land a few ms off, as on the robot (the tuner's first robot
        // run, 2026-12-12, failed every speed from 1000 up on exactly this).
        sim.shooter.setPositionReadJitterS(READ_JITTER_S, 7);
        List<Double> trueRpm = new ArrayList<>();
        final int[] passTick = {-1};
        final int[] apart = {0};
        final double[] secondMost = {0.0};
        run(opMode, sim, 7000, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            Object st = OpMode.blackboard.get(STATE);
            if (passTick[0] < 0 && !"tuning".equals(String.valueOf(st)) && !"idle".equals(String.valueOf(st))) passTick[0] = tick;
            g1.x = passTick[0] > 0 && tick >= passTick[0] + 50 && tick < passTick[0] + 53;
            trueRpm.add(sim.shooterRpm());
            if (passTick[0] < 0) {
                if (Math.abs(sim.shooter.getPower() - sim.shooter2.getPower()) > 0.01) apart[0]++;
                secondMost[0] = Math.max(secondMost[0], sim.shooter2.getPower());
            }
        }, null);
        String report = String.valueOf(OpMode.blackboard.get(REPORT));
        System.out.println("==== " + what + "\n" + report);
        assertTrue(report.contains("RESULT: PASS"), what + ": the tune ends with PASS\n" + report);
        double took = passTick[0] * 0.02;
        assertTrue(took > 0 && took < MOST_TUNE_S, what + ": the tune took " + took + " s");
        assertEquals(1889.1, number(report, "V2_SHOOTER[.]ffReferenceMaxTicksPerSec = ([0-9.]+);"), 1889.1 * 0.015,
                what + ": the feedforward finds the sim's top speed");
        assertTrue(number(report, "V2_SHOOTER[.]kS = ([0-9.]+);") < 0.015, what + ": kS is about 0 on a frictionless flywheel");
        assertTrue(report.contains("V2_SHOOTER.gainScheduleRpm = new double[] {500.0, 3120.0};"),
                "the gain schedule has the idle and the shooting speed");
        assertTrue(report.contains("APPLIED LIVE"), "on PASS it is applied live");
        // The X hold with the tuned settings: 2 s to arrive, then 5 s.
        int from = passTick[0] + 200, to = from + 250;
        double sum = 0;
        int in = 0;
        for (int i = from; i < to; i++) {
            sum += trueRpm.get(i);
            if (Math.abs(trueRpm.get(i) - TunerSettings.TUNE_TARGET_RPM) <= 50.0) in++;
        }
        double mean = sum / (to - from);
        System.out.printf("%s: %.0f s; X hold (true speed) mean %.1f, %.0f %% in +-50%n", what, took, mean, 100.0 * in / (to - from));
        assertEquals(TunerSettings.TUNE_TARGET_RPM, mean, 15.0, what + ": holds the shooting speed on average (true speed)");
        assertTrue(in >= 0.95 * (to - from), what + ": 95 % of the hold within +-50 rpm (true speed): " + 100.0 * in / (to - from));
        ticksApart = apart[0];
        secondMotorMost = secondMost[0];
        return report;
    }

    static int ticksApart;
    static double secondMotorMost;

    @Test
    void theFullTunePassesInUnderTwoMinutesAndTurnsOnBangBang() {
        String report = tuneAndCheck(TUNER, new BioHorsV2Sim(), "normal wheel");
        assertTrue(number(report, "V2_SHOOTER[.]bangBangRpm = ([0-9.]+);") > 0, "bang-bang is on");
        assertEquals(0.0, secondMotorMost, 0.0, "one motor picked: shooter2 is never driven");
        assertTrue(telemetrySaid("turn on twoMotors in Panels"), "it says shooter2 is there but not used");
    }

    /** Two motors speed the wheel up about twice as fast, a heavier wheel half as fast. */
    @Test
    void aLighterWheelPassesToo() {
        tuneAndCheck(TUNER, new BioHorsV2Sim(2 * BioHorsSim.SHOOTER_RESPONSE_PER_S), "twice as quick");
    }

    @Test
    void aHeavierWheelPassesToo() {
        tuneAndCheck(TUNER, new BioHorsV2Sim(0.5 * BioHorsSim.SHOOTER_RESPONSE_PER_S), "half as quick");
    }

    @Test
    void withTwoMotorsBothGetTheSamePowerForTheWholeTune() {
        tuneAndCheck(ConfiguredV2ShooterTuner.CLASS, new BioHorsV2Sim(2 * BioHorsSim.SHOOTER_RESPONSE_PER_S), "two motors");
        assertTrue(telemetrySaid("Tuning BOTH motors"), "the screen says both");
        assertEquals(1.0, secondMotorMost, 1e-9, "shooter2 was driven, up to full power");
        // Not 0: where the tuner cuts the power between two steps, shooter2 follows one loop later.
        assertTrue(ticksApart <= 5, "shooter2 has shooter's power: apart for " + ticksApart + " loops");
    }

    /** A wheel far too slow to tune still ends on time, as a FAIL with nothing applied. */
    @Test
    void aHopelessWheelStillEndsInTwoMinutes() {
        BioHorsV2Sim sim = new BioHorsV2Sim(0.25);
        List<String> states = new ArrayList<>();
        run(sim, 6100, (phase, tick, g1, g2) -> { }, states);
        assertEquals("FAIL", states.get(5 + (int) (MOST_TUNE_S / 0.02)), "over and failed by 2 minutes");
        assertTrue(String.valueOf(OpMode.blackboard.get(REPORT)).contains("NOT APPLIED"));
        assertEquals(0.0, sim.shooter.getPower(), 1e-9, "power off");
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
