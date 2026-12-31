package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.auto.TwoTipV2Auto;
import org.firstinspires.ftc.teamcode.zenith.ScoreCommand;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.Test;

/**
 * The commands package on the V2 sim (IvyCommandsProbe): an AutoVolley waits for the flywheel, opens
 * the gate for exactly its fire window and shuts it; a DriveLeg arrives where it was sent; a DriveLeg
 * whose robot is held still gives up as STUCK after TwoTipV2Auto.STUCK_S.
 */
class IvyCommandsTest {

    static final double TICK_S = OpModeRunner.DEFAULT_TICK_SECONDS;

    @Test
    void volleyAndDriveLegsBehaveAsTheAutosDid() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        sim.placeAt(IvyCommandsProbe.START.x(), IvyCommandsProbe.START.y(), IvyCommandsProbe.START.heading());
        OpMode.blackboard.clear();
        double[] frozen = new double[3];
        OpModeRunner.forTeamClass(IvyCommandsProbe.class, sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .keepBlackboard(true)
                .tickSeconds(TICK_S)
                .initLoopTicks(2)
                .activeTicks((int) Math.round(12.0 / TICK_S))
                .eachTick(dt -> {
                    sim.step(dt);
                    // Once the second leg runs, the robot is stuck: it stays where it was.
                    if ("LEG2".equals(OpMode.blackboard.get(IvyCommandsProbe.PHASE)) && sim.blocker == null) {
                        frozen[0] = sim.drivePlant.getX();
                        frozen[1] = sim.drivePlant.getY();
                        frozen[2] = sim.drivePlant.getHeading();
                        sim.blocker = at -> frozen.clone();
                    }
                })
                .run();

        java.util.Map<String, Object> bb = OpMode.blackboard;
        double fireStart = (Double) bb.get(IvyCommandsProbe.FIRE_START_S);
        double fireEnd = (Double) bb.get(IvyCommandsProbe.FIRE_END_S);
        String seen = bb.toString();
        assertEquals(Boolean.TRUE, bb.get(IvyCommandsProbe.VOLLEY_FIRED), "the volley fired: " + seen);
        assertTrue(fireStart > 0.1, "it waited for the flywheel before opening the gate: " + seen);
        double window = TwoTipV2Auto.VOLLEY * ScoreCommand.FEED_S_PER_PIECE + ScoreCommand.FEED_EXTRA_S;
        assertEquals(window, fireEnd - fireStart, 1.5 * TICK_S, "fired for its window: " + seen);
        assertEquals(0, bb.get(IvyCommandsProbe.GATE_WRONG_TICKS), "gate open exactly while firing: " + seen);
        assertEquals(0, bb.get(IvyCommandsProbe.FEED_WRONG_TICKS), "fed at 0.95 all through the volley: " + seen);

        assertEquals("ARRIVED", bb.get(IvyCommandsProbe.LEG1), seen);
        double leg1X = (Double) bb.get(IvyCommandsProbe.LEG1_END_X);
        assertEquals(IvyCommandsProbe.START.x() + IvyCommandsProbe.LEG1_IN, leg1X, 1.5, "leg 1 arrived: " + seen);

        assertEquals("STUCK", bb.get(IvyCommandsProbe.LEG2), "leg 2 gave up stuck: " + seen);
        double stuckFor = (Double) bb.get(IvyCommandsProbe.LEG2_END_S) - (Double) bb.get(IvyCommandsProbe.LEG2_START_S);
        assertTrue(stuckFor >= TwoTipV2Auto.STUCK_S && stuckFor <= TwoTipV2Auto.STUCK_S + 0.5,
                "gave up STUCK_S after it stopped moving: " + stuckFor + " s; " + seen);
        OpMode.blackboard.clear();
    }
}
