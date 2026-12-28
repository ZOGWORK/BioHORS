package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.hardware.PwmControl;

import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * The Servo Range Test OpMode, unchanged, on the V2 sim: B in INIT picks the next servo, the dpad
 * steps only that servo through 0..1, and A switches its pulse range, read back from the port.
 */
class ServoRangeTestSimTest {

    @Test
    void stepsOnlyThePickedServoAndSwitchesItsPulseRange() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        double gateAtStart = sim.gate.getPosition();
        List<Double> highUs = new ArrayList<>();
        List<double[]> ticks = new ArrayList<>();   // picked servo (turretServo) and the gate
        OpModeRunResult result = OpModeRunner.forTeamClass("org.firstinspires.ftc.teamcode.opmodes.ServoRangeTest", sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .initLoopTicks(10)
                .activeTicks(60)
                .gamepads((p, t, g1, g2) -> {
                    // INIT: B twice then X once lands on the gate; X once more back to turretServo.
                    if (p == OpModePhase.INIT) {
                        g1.b = t == 1 || t == 3;
                        g1.x = t == 5 || t == 7;
                        return;
                    }
                    // PLAY: dpad up twice (0.5 -> 1.0), down four times (-> 0, then held at 0).
                    g1.dpad_up = t == 5 || t == 10;
                    g1.dpad_down = t == 20 || t == 25 || t == 30 || t == 35 || t == 40;
                    g1.a = t == 50;
                    g1.right_bumper = t == 43 || t == 46;
                    g1.left_bumper = t == 48;
                })
                .eachTick(dt -> {
                    ticks.add(new double[] {sim.turretServo.getPosition(), sim.gate.getPosition()});
                    highUs.add(((PwmControl) sim.turretServo).getPwmRange().usPulseUpper);
                })
                .run();

        int init = 10;
        assertEquals(1.0, ticks.get(init + 15)[0], 1e-9, "two dpad ups take turretServo from 0.5 to 1");
        assertEquals(0.0, ticks.get(init + 41)[0], 1e-9, "four downs and one more hold it at 0");
        assertEquals(0.01, ticks.get(init + 55)[0], 1e-9, "bumpers: two up and one down, 0.01 each");
        for (double[] t : ticks) assertEquals(gateAtStart, t[1], 1e-9, "the gate is never driven");

        assertEquals(2400.0, highUs.get(init + 45), 1e-9, "the turret starts on the range it holds still on");
        PwmControl.PwmRange r = ((PwmControl) sim.turretServo).getPwmRange();
        assertEquals(500.0, r.usPulseLower, 1e-9, "A switched to the trial range");
        assertEquals(2450.0, r.usPulseUpper, 1e-9, "never the 2500 us the Axon spins at");

        List<List<String>> screens = result.telemetry().transmissions();
        String last = String.join("\n", screens.get(screens.size() - 1));
        assertTrue(last.contains("turretServo"), last);
        assertTrue(last.contains("WARNING"), "the trial range can spin the Axon: " + last);
        assertTrue(last.contains("500 - 2450 us"), last);
        assertTrue(last.contains("341 deg"), "spec 0 to 1 on the trial range: " + last);
    }
}
