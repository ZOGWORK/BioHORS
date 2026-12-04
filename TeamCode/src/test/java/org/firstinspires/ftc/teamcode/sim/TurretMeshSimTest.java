package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * The Turret Mesh OpMode, unchanged, on the V2 sim: INIT holds both turret servos at the forward
 * position (where the gears are meshed), and the dpad walks the turret to each limit.
 */
class TurretMeshSimTest {

    // Written out here on purpose, not read from V2Constants, so a wrong constant cannot also be
    // the expectation: forward is 40 deg of servo travel past the servo's middle (300 deg range).
    static final double FORWARD = 0.5 + 40.0 / 300.0;     // turret 0
    static final double RIGHT_LIMIT = 0.0;   // turret -190 (clockwise): the servo's end, FORWARD - 190/300
    static final double LEFT_LIMIT = 1.0;    // turret +110: the servo's other end, FORWARD + 110/300

    static final int INIT_TICKS = 25;
    static final int STAGE_TICKS = 400;  // 8 s: the longest walk, 300 deg at 45 deg/s, takes 6.7 s

    @Test
    void initHoldsForwardAndTheDpadReachesEachLimit() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        List<double[]> init = new ArrayList<>(), active = new ArrayList<>();
        final OpModePhase[] phase = {OpModePhase.INIT};
        OpModeRunner.forTeamClass("org.firstinspires.ftc.teamcode.opmodes.TurretMesh", sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .initLoopTicks(INIT_TICKS)
                .activeTicks(3 * STAGE_TICKS)
                .gamepads((p, t, g1, g2) -> {
                    phase[0] = p;
                    int stage = p == OpModePhase.ACTIVE ? t / STAGE_TICKS : -1;
                    g1.dpad_right = stage == 0;
                    g1.dpad_left = stage == 1;
                    g1.a = stage == 2;
                })
                .eachTick(dt -> {
                    sim.step(dt);
                    double[] s = {sim.turretLeft.getPosition(), sim.turretRight.getPosition()};
                    (phase[0] == OpModePhase.ACTIVE ? active : init).add(s);
                })
                .run();

        assertTrue(init.size() >= INIT_TICKS - 1, "INIT ran: " + init.size());
        for (double[] s : init) {
            assertEquals(FORWARD, s[0], 1e-9, "left servo at forward during INIT");
            assertEquals(FORWARD, s[1], 1e-9, "right servo at forward during INIT");
        }
        assertEquals(RIGHT_LIMIT, active.get(STAGE_TICKS - 1)[0], 1e-6, "dpad right reaches the right limit");
        assertEquals(LEFT_LIMIT, active.get(2 * STAGE_TICKS - 1)[0], 1e-6, "dpad left reaches the left limit");
        assertEquals(FORWARD, active.get(3 * STAGE_TICKS - 1)[0], 1e-6, "A comes back to forward");
        // Slow, not a jump: one tick after dpad right is pressed it has moved less than 2 deg.
        assertTrue(FORWARD - active.get(1)[0] < 2.0 / 300.0, "walks slowly: " + active.get(1)[0]);
    }
}
