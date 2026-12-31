package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * Y in MANUAL (turret locked forward): no shot while the robot faces away from the hive, a shot in its general
 * direction, and with the left trigger held the shot waits for the auto-aim (the team, 2026-12-31). The robot
 * stands at (-40, -40); the south cell's aim point is written out here.
 */
class YNeedsHiveSimTest {

    private static final double X = -40.0, Y = -40.0;
    private static final double TO_HIVE_RAD = Math.atan2(-15.264 - Y, -12.75 - X);
    private static final int Y_AT = 100;

    private double offWhenOpenedDeg;
    private int openTicks, greenTicks;
    private String screens;

    @AfterEach
    void clear() {
        OpMode.blackboard.clear();
    }

    /** Runs MANUAL from this heading, Y at 2 s; the driver holds the left trigger from there, or turns from turnFrom on. */
    private void run(String opMode, double x, double headingRad, boolean leftTrigger, int turnFrom) {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        V2TeleOpSimTest.startAt(sim, x, Y, headingRad);
        offWhenOpenedDeg = Double.NaN;
        openTicks = greenTicks = 0;
        int[] tick = {0};
        OpModeRunResult result = OpModeRunner.forTeamClass("org.firstinspires.ftc.teamcode.teleop." + opMode, sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .keepBlackboard(true).initLoopTicks(5).activeTicks(450)
                .gamepads((p, k, g1, g2) -> {
                    if (p != OpModePhase.ACTIVE) return;
                    g1.x = V2TeleOpSimTest.doubleTap(k, 20);
                    g1.left_trigger = leftTrigger && k >= Y_AT - 5 ? 1f : 0f;
                    g1.y = k >= Y_AT && k < Y_AT + 3;
                    g1.right_stick_x = k >= turnFrom && k < turnFrom + 60 ? 1f : 0f;
                })
                .eachTick(dt -> {
                    sim.step(dt);
                    if (sim.gate.getPosition() != V2Constants.GATE_OPEN) return;
                    if (openTicks++ == 0) offWhenOpenedDeg = Math.abs(Math.toDegrees(
                            Math.IEEEremainder(TO_HIVE_RAD - sim.drivePlant.getHeading(), 2 * Math.PI)));
                    if (sim.light.getPosition() == V2Constants.LIGHT_GREEN) greenTicks++;
                })
                .run();
        StringBuilder all = new StringBuilder();
        result.telemetry().transmissions().forEach(t -> all.append(String.join("\n", t)).append('\n'));
        screens = all.toString();
        assertTrue(screens.contains("MANUAL"), "the mode under test");
    }

    private static final int NEVER = 100000;

    @Test
    void facingAwayYDoesNothing() {
        for (String opMode : new String[] {"V2TeleOp", "V3TestingTeleOp"}) {
            for (double off : new double[] {180, 90, -90}) {
                run(opMode, X, TO_HIVE_RAD + Math.toRadians(off), false, NEVER);
                assertEquals(0, openTicks, opMode + ": no shot facing " + off + " deg off");
                assertTrue(screens.contains("NO SHOT: facing away"), "and the screen says why");
            }
        }
    }

    @Test
    void inTheGeneralDirectionYShootsWithoutTheLeftTrigger() {
        for (double off : new double[] {40, -40}) {
            run("V3TestingTeleOp", X, TO_HIVE_RAD + Math.toRadians(off), false, NEVER);
            assertTrue(openTicks > 100, "shoots " + off + " deg off: " + openTicks);
            assertEquals(0, greenTicks, "but it is not aimed, so no green");
        }
        run("V3TestingTeleOp", X, TO_HIVE_RAD, false, NEVER);
        assertTrue(openTicks > 100 && greenTicks > 40, "aimed: green and purple, " + greenTicks);
    }

    @Test
    void withTheLeftTriggerTheShotWaitsForTheAutoAim() {
        run("V3TestingTeleOp", X, TO_HIVE_RAD + Math.PI - 0.1, true, NEVER);
        assertTrue(openTicks > 100, "it turned round and shot: " + openTicks);
        assertTrue(offWhenOpenedDeg <= 3.5, "lined up first: " + offWhenOpenedDeg + " deg off");
        assertTrue(greenTicks > 40, "green and purple, " + greenTicks);
    }

    /** The driver turns right round once the gate is open: it shuts. A whole window is 130 ticks. */
    @Test
    void turningAwayStopsTheVolley() {
        run("V3TestingTeleOp", X, TO_HIVE_RAD, false, Y_AT + 45);
        assertTrue(openTicks > 0 && openTicks < 100, "shut early: " + openTicks);
    }

    /** Off the field, the position cannot say where the hive is: MANUAL still shoots. */
    @Test
    void withThePositionLostYStillShoots() {
        run("V3TestingTeleOp", -140.0, Math.PI, false, NEVER);
        assertTrue(openTicks > 100, "shoots: " + openTicks);
        assertFalse(screens.contains("NO SHOT"), "nothing refused");
    }
}
