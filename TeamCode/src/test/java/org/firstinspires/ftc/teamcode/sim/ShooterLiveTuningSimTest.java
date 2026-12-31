package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.horizon36596.simloop.opmode.GamepadScript;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.BiConsumer;

/**
 * Shooter Live Tuning on the V2 sim: each motor alone while its button is held, then the wheel under
 * the page's numbers, with the second motor joining, the target moving and a direction flipping live.
 * The sim does not join the two shafts (BioHorsV2Sim.shooter2): fighting is SecondShooterMotorTest's.
 */
class ShooterLiveTuningSimTest {

    private static final int INIT = 5;
    private static final double GATE_OPEN = 0.72;   // literal, as in ReelHoopTeleOpSimTest

    /** Per active tick: shooter power, shooter2 power, rpm, gate, intake power, shooter2 reversed (1). */
    private static List<double[]> run(BioHorsV2Sim sim, String opMode, int ticks, GamepadScript pad, Typist typist, List<String> screens) {
        List<double[]> out = new ArrayList<>();
        OpModeRunResult result = OpModeRunner.forTeamClass(opMode, sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .keepBlackboard(true)
                .initLoopTicks(INIT)
                .activeTicks(ticks)
                .gamepads((p, t, g1, g2) -> {
                    if (p != OpModePhase.ACTIVE) return;
                    @SuppressWarnings("unchecked")
                    BiConsumer<String, Object> page = (BiConsumer<String, Object>) OpMode.blackboard.get(ConfiguredShooterLiveTuning.TYPE);
                    typist.at(t, page);
                    pad.apply(p, t, g1, g2);
                })
                .eachTick(dt -> {
                    sim.step(dt);
                    out.add(new double[] {sim.shooter.getPower(), sim.shooter2.getPower(), sim.shooterRpm(), sim.gate.getPosition(),
                            sim.intake.getPower(), sim.shooter2.getDirection() == DcMotorSimple.Direction.REVERSE ? 1 : 0});
                })
                .run();
        for (List<String> s : result.telemetry().transmissions()) screens.add(String.join("\n", s));
        return out.subList(out.size() - ticks, out.size());
    }

    private interface Typist {
        void at(int tick, BiConsumer<String, Object> page);
    }

    @Test
    void bothMotorsAreCheckedAndTunedLiveFromOnePage() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        List<String> screens = new ArrayList<>();
        List<double[]> t = run(sim, ConfiguredShooterLiveTuning.CLASS, 900, (p, k, g1, g2) -> {
            g1.dpad_left = k >= 10 && k < 40;
            g1.dpad_right = k >= 50 && k < 80;
            g1.x = k == 100 || k == 565 || k == 760;
            g1.y = k >= 500 && k < 530;
            g1.b = k == 880;
        }, (k, page) -> {
            if (k == 90) page.accept("twoMotors", false);   // on by default
            if (k == 300) page.accept("twoMotors", true);
            if (k == 320) page.accept("targetRpm", 2800.0);
            if (k == 440) page.accept("shooter2Power", 0.5);
            if (k == 540) page.accept("shooter2Reversed", false);
        }, screens);

        for (int k = 0; k < 9; k++) assertEquals(0.0, t.get(k)[0] + t.get(k)[1], 0.0, "nothing spins at PLAY");
        assertEquals(0.25, t.get(30)[0], 1e-9, "dpad left: only shooter");
        assertEquals(0.0, t.get(30)[1], 1e-9);
        assertEquals(0.0, t.get(45)[0], 1e-9, "only while held");
        assertEquals(0.0, t.get(70)[0], 1e-9, "dpad right: only shooter2");
        assertEquals(0.25, t.get(70)[1], 1e-9);
        assertEquals(0.0, t.get(90)[1], 1e-9, "only while held");

        assertEquals(3120, t.get(295)[2], 60, "X spins to the page's target");
        assertEquals(0.0, t.get(295)[1], 1e-9, "one motor with twoMotors off");
        assertTrue(t.get(310)[1] > 0.3, "twoMotors joins shooter2 without a restart");
        assertEquals(t.get(310)[0], t.get(310)[1], 1e-9, "both at the same power");
        assertEquals(2800, t.get(435)[2], 60, "a typed target is followed live");
        assertEquals(0.5 * t.get(480)[0], t.get(480)[1], 1e-9, "shooter2Power halves shooter2");

        assertEquals(GATE_OPEN, t.get(520)[3], 1e-9, "Y opens the gate");
        assertEquals(0.65, t.get(510)[4], 1e-9, "and feeds");
        assertTrue(Math.abs(t.get(535)[3] - GATE_OPEN) > 0.1, "let go: shut");

        assertEquals(1.0, t.get(535)[5], 0.0);
        for (int k = 545; k < 755; k++) assertEquals(0.0, Math.abs(t.get(k)[0]) + Math.abs(t.get(k)[1]), 0.0, "a flipped direction stops both, tick " + k);
        assertTrue(Math.abs(t.get(566)[2]) > 50, "X at 565 came while the wheel still coasted: " + t.get(566)[2]);
        assertEquals(1.0, t.get(566)[5], 0.0, "the direction is not switched on a turning wheel");
        assertEquals(0.0, t.get(755)[5], 0.0, "switched once it is still");
        assertTrue(t.get(800)[0] > 0.3, "X spins it again");
        assertEquals(0.0, t.get(885)[0], 1e-9, "B stops it");

        String last = screens.get(screens.size() - 1);
        assertTrue(last.contains("V2_SHOOTER.targetRpm: 3120 -> 2800"), "what to save is listed: " + last);
        assertTrue(last.contains("SHOOTER_2_POWER: 1 -> 0.5"), last);
    }

    /** The Comp TeleOp takes a new target from the same page mid-match, with the driver's trim kept on top. */
    @Test
    void theTeleopFollowsATypedTargetLive() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        OpMode.blackboard.put(ConfiguredV2TeleOp.ALWAYS_FULL, true);
        OpMode.blackboard.put(ConfiguredV2TeleOp.SHOT_TABLE, false);   // with it on, the distance sets the speed
        try {
            List<double[]> t = run(sim, ConfiguredV2TeleOp.CLASS, 500, (p, k, g1, g2) -> g1.dpad_right = k == 100,
                    (k, page) -> {
                        if (k == 250) page.accept("targetRpm", 2600.0);
                    }, new ArrayList<>());
            // kP 0.003 settles about 50 rpm under in this sim (about 30 on the robot, its log of 2026-12-31).
            assertEquals(3170, t.get(245)[2], 60, "3120 and one trim press");
            assertEquals(2650, t.get(495)[2], 60, "the typed 2600 and the same trim");
        } finally {
            OpMode.blackboard.remove(ConfiguredV2TeleOp.ALWAYS_FULL);
            OpMode.blackboard.remove(ConfiguredV2TeleOp.SHOT_TABLE);
        }
    }
}
