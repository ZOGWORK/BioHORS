package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.util.List;

/**
 * The Comp and V3 Testing TeleOps, unchanged: the shooter speed follows the distance, in MANUAL and out of it, with the
 * drivers' adjustment added on top, and falls back to the usual speed when the position is lost. Speeds are
 * written out here (the table's row x 0.968, to the nearest 10); the sim's wheel settles about 50 rpm under.
 */
class V3RegressionSimTest {

    private static final String V3 = "org.firstinspires.ftc.teamcode.teleop.V3TestingTeleOp";
    private static final String COMP = "org.firstinspires.ftc.teamcode.teleop.V2TeleOp";
    private String screen;
    private int presses;

    @AfterEach
    void clear() {
        OpMode.blackboard.clear();
    }

    /** The wheel's true speed at the end of a Y volley from this spot, rpm. */
    private double volleyRpm(String opMode, boolean manual, double x, double y) {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        V2TeleOpSimTest.startAt(sim, x, y, Math.atan2(-15.264 - y, -12.75 - x));   // facing the hive: Y needs it
        double[] firing = {Double.NaN};
        OpModeRunResult result = OpModeRunner.forTeamClass(opMode, sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .keepBlackboard(true).initLoopTicks(5).activeTicks(400)
                .gamepads((p, k, g1, g2) -> {
                    if (p != OpModePhase.ACTIVE) return;
                    g1.x = manual && V2TeleOpSimTest.doubleTap(k, 20);
                    g1.y = k == 100;
                    g1.dpad_right = k >= 60 && k < 60 + 4 * presses && k % 4 < 2;
                })
                .eachTick(dt -> {
                    sim.step(dt);
                    if (sim.gate.getPosition() == 0.72) firing[0] = sim.shooterRpm();
                })
                .run();
        List<List<String>> screens = result.telemetry().transmissions();
        screen = String.join("\n", screens.get(screens.size() - 1));
        assertEquals(manual, screen.contains("MANUAL"), "the mode under test: " + screen);
        return firing[0];
    }

    @Test
    void theSpeedFollowsTheDistanceInManualToo() {
        for (boolean manual : new boolean[] {true, false}) {
            assertEquals(3120, volleyRpm(V3, manual, -13.0, -57.0), 60, "48 in");
            assertTrue(screen.contains("-> 3120 rpm"), screen);
            assertEquals(3350, volleyRpm(V3, manual, -62.4, -62.4), 60, "the corner, 73 in");
            assertTrue(screen.contains("-> 3350 rpm"), screen);
        }
    }

    @Test
    void theCompTeleOpsSpeedFollowsTheDistanceTooInManualAndOut() {
        for (boolean manual : new boolean[] {true, false}) {
            assertEquals(3120, volleyRpm(COMP, manual, -13.0, -57.0), 60, "48 in");
            assertEquals(3350, volleyRpm(COMP, manual, -62.4, -62.4), 60, "the corner, 73 in");
            assertTrue(screen.contains("-> 3350 rpm"), screen);
        }
    }

    /** The dpad adds to whatever the distance gives, near and far alike: an offset, not a fixed speed. */
    @Test
    void anAdjustmentIsAnOffsetToTheDistancesSpeed() {
        presses = 2;   // + 2 x 50
        assertEquals(3220, volleyRpm(COMP, true, -13.0, -57.0), 60, "48 in: 3120 + 100");
        assertTrue(screen.contains("-> 3220 rpm (+100 yours)"), screen);
        assertEquals(3450, volleyRpm(COMP, true, -62.4, -62.4), 60, "the corner: 3350 + 100");
        assertTrue(screen.contains("-> 3450 rpm (+100 yours)"), screen);
    }

    /** As on the robot on 2026-12-31: the Pinpoint said 129 in, off the field. */
    @Test
    void aLostPositionUsesTheUsualSpeedAndSaysSo() {
        assertEquals(3150, volleyRpm(V3, true, -140.0, 30.0), 60);
        assertTrue(screen.contains("POSITION LOST -> 3150 rpm"), screen);
    }
}
