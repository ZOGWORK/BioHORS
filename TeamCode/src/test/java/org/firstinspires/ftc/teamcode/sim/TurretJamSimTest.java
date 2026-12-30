package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.fakehardware.FakeAnalogInput;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

/** The turret's jam protection (TurretGuard) in the unchanged Comp TeleOp, and its calibration in Turret Mesh. */
class TurretJamSimTest {

    static final double FORWARD_V = 1.7, DEG_PER_V = 108.0;   // made up: any line will do

    private final FakeAnalogInput wire = new FakeAnalogInput(0.0, 3.3);

    @BeforeEach
    @AfterEach
    void clean() {
        OpMode.blackboard.clear();
    }

    private void wireSays(double deg) {
        wire.setVoltage(FORWARD_V + deg / DEG_PER_V);
    }

    @Test
    void compTeleOpLetsAJammedTurretGoShowsItAndHoldXTriesAgain() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        sim.hardwareMap.register("turretPosition", wire);   // literal: the name for the robot's configuration
        V2TeleOpSimTest.startAt(sim, -40.0, -40.0, 0.0);
        OpMode.blackboard.put(ConfiguredV2TeleOp.TURRET_SENSE, new double[] {FORWARD_V, DEG_PER_V});
        wireSays(0.0);
        List<Boolean> on = new ArrayList<>();
        // Jammed at forward from the start until tick 200; X held from 250; it moves freely then.
        List<V2TeleOpSimTest.Sample> s = V2TeleOpSimTest.run(sim, 450,
                (phase, tick, g1, g2) -> g1.x = phase == OpModePhase.ACTIVE && tick >= 250 && tick < 330,
                tick -> {
                    on.add(sim.turretServo.isPwmEnabled());
                    wireSays(tick < 200 ? 0.0 : sim.turretDeg());
                });
        assertTrue(Math.abs(sim.turretDeg()) > 20.0, "this spot needs a real turn: " + sim.turretDeg());
        int off = on.indexOf(false);
        assertTrue(off > 20 && off < 75, "let go at tick " + off);
        for (int i = off; i < 250; i++) assertFalse(on.get(i), "stays off, tick " + i);
        assertEquals(V2Constants.LIGHT_RED, s.get(off + 5).light, 1e-9, "red light");
        assertTrue(V2TeleOpSimTest.telemetrySaid("TURRET JAMMED"), "the screen says so");
        assertTrue(on.get(449), "hold X: on again");
        assertEquals(V2Constants.LIGHT_BLUE, s.get(340).light, 1e-9, "the reset's blue, not red");
    }

    @Test
    void aGoodTurretIsNeverLetGoInTheTeleOp() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        sim.hardwareMap.register("turretPosition", wire);
        V2TeleOpSimTest.startAt(sim, -40.0, -40.0, 0.0);
        OpMode.blackboard.put(ConfiguredV2TeleOp.TURRET_SENSE, new double[] {FORWARD_V, DEG_PER_V});
        wireSays(0.0);
        V2TeleOpSimTest.run(sim, 1500,   // 30 s of driving and spinning both ways
                (phase, tick, g1, g2) -> {
                    if (phase != OpModePhase.ACTIVE) return;
                    g1.right_stick_x = (float) Math.sin(tick / 40.0);
                    g1.left_stick_y = (float) (0.4 * Math.cos(tick / 25.0));
                },
                tick -> {
                    assertTrue(sim.turretServo.isPwmEnabled(), "let go at tick " + tick);
                    wireSays(sim.turretDeg());
                });
        assertFalse(V2TeleOpSimTest.telemetrySaid("TURRET JAMMED"));
    }

    @Test
    void turretMeshFindsTheCalibration() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        sim.hardwareMap.register("turretPosition", wire);
        wireSays(0.0);
        OpModeRunResult r = OpModeRunner.forTeamClass("org.firstinspires.ftc.teamcode.opmodes.TurretMesh", sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .initLoopTicks(10)
                .activeTicks(1100)
                .gamepads((p, t, g1, g2) -> {
                    if (p != OpModePhase.ACTIVE) return;
                    g1.dpad_right = t >= 100 && t < 500;
                    g1.dpad_left = t >= 500;
                })
                .eachTick(dt -> {
                    sim.step(dt);
                    wireSays(sim.turretDeg());
                })
                .run();
        List<List<String>> all = r.telemetry().transmissions();
        String last = String.join("\n", all.get(all.size() - 1));
        java.util.regex.Matcher m = java.util.regex.Pattern
                .compile("FORWARD_VOLTS = ([-0-9.]+), TURRET_SENSE_DEG_PER_VOLT = ([-0-9.]+)").matcher(last);
        assertTrue(m.find(), last);
        assertEquals(FORWARD_V, Double.parseDouble(m.group(1)), 0.01);
        assertEquals(DEG_PER_V, Double.parseDouble(m.group(2)), 1.0);   // the sim servo stops a hair short
    }
}
