package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.aim.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Four pollen from far and near with a wheel each pollen slows, as the robot's does: V2TeleOp itself, real balls. From
 * the corner the feed must wait for the wheel (V2Constants.FAR_SHOT_FEED); nearer the volley must not change at all.
 */
class FarShotFeedSimTest {

    /** How fast the wheel answers its power, 1/s, and each pollen's drag on it: APPROX, set so that the old feed sags as
     *  the robot's wheel did in V2TeleOp-20261231-173947.rlog (the corner volley: 3266 at the gate, down to 3069 over four
     *  pollen, one made). The sim then gives 3289 down to 3064, and one made. */
    private static final double WHEEL_RESPONSE_PER_S = 1.0, POLLEN_DRAG = 0.9, POLLEN_S = 0.1;

    @AfterEach
    void clear() {
        OpMode.blackboard.clear();
    }

    /** One volley of 4: the wheel's speed as each pollen leaves, and how many went in. */
    private static final class Volley {
        final List<Double> rpm = new ArrayList<>();
        final List<String> trace = new ArrayList<>();
        int scored;
        double seconds;

        double slowest() {
            return rpm.stream().mapToDouble(r -> r).min().orElse(0);
        }

        @Override public String toString() {
            return String.format(Locale.ROOT, "%s rpm, %d in, %.2f s", rpm, scored, seconds);
        }
    }

    private static Volley volley(double x, double y, double h, boolean farFeed) throws IOException {
        double grip = ShotModel.GRIP_EFFICIENCY;
        ShotModel.GRIP_EFFICIENCY = ShotModel.V2_GRIP_EFFICIENCY;
        try {
            OpMode.blackboard.clear();
            BioHorsV2Sim sim = new BioHorsV2Sim(WHEEL_RESPONSE_PER_S);
            V2TeleOpSimTest.startAt(sim, x, y, h);
            OpMode.blackboard.put(ConfiguredV2TeleOp.SHOT_TABLE, true);
            OpMode.blackboard.put(ConfiguredV2TeleOp.DESIGNED_HOOD, true);
            OpMode.blackboard.put(ConfiguredV2TeleOp.FAR_FEED, farFeed);
            File assets = new File(PhysicsTipDemoTest.projectRoot(), "TeamCode/src/main/assets/autos");
            BiobuzzMatch match = new BiobuzzMatch(sim, PhysicsTipDemoTest.readJson(new File(assets, "biobuzz.field.json")),
                    PhysicsTipDemoTest.readJson(new File(assets, "robot-v2.json")), true, 4).usePhysics();
            Volley v = new Volley();
            double[] dragLeft = {0}, t = {0}, first = {0};
            OpModeRunner.forTeamClass(ConfiguredV2TeleOp.CLASS, sim.hardwareMap)
                    .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                    .keepBlackboard(true).initLoopTicks(25).activeTicks(600)
                    .gamepads((p, k, g1, g2) -> g1.y = p == OpModePhase.ACTIVE && k >= 50 && k < 53)
                    .eachTick(dt -> {
                        double against = -Math.signum(sim.shooter.getPhysicalVelocityTicksPerSecond());
                        sim.shooter.setExternalTorqueFraction(dragLeft[0] > 0 ? against * POLLEN_DRAG : 0);
                        dragLeft[0] -= dt;
                        t[0] += dt;
                        sim.step(dt);
                        int before = match.launched();
                        double rpm = sim.shooterRpm();
                        match.step(dt);
                        v.trace.add(String.format(Locale.ROOT, "%.0f %.2f %.2f", rpm, sim.intake.getPower(), sim.transfer.getPower()));
                        if (match.launched() > before) {
                            if (v.rpm.isEmpty()) first[0] = t[0];
                            v.rpm.add((double) Math.round(rpm));
                            v.seconds = t[0] - first[0];
                            dragLeft[0] = POLLEN_S;
                        }
                    })
                    .run();
            v.scored = match.scored();
            return v;
        } finally {
            ShotModel.GRIP_EFFICIENCY = grip;
        }
    }

    @Test
    void fromTheCornerEveryPollenLeavesWithTheWheelBackAtSpeed() throws IOException {
        Volley before = volley(-62.5, -62.4, 0, false), now = volley(-62.5, -62.4, 0, true);
        System.out.println("CORNER before " + before + " | now " + now);
        double table = ShotTable.RPM[ShotTable.RPM.length - 1];
        assertTrue(before.slowest() < table - 150, "the sim's wheel sags as the robot's did: " + before);
        assertEquals(4, now.rpm.size(), "all four still leave: " + now);
        assertTrue(now.slowest() > table - 60, "each leaves at speed: " + now);
        assertEquals(4, now.scored, "and goes in: " + now);
        assertTrue(now.seconds < 3.0, "without dragging on: " + now);
    }

    @Test
    void nearerNothingChanges() throws IOException {
        for (double[] p : new double[][] {{-40, -50, 0}, {-20, -46, Math.PI / 2}}) {
            Volley before = volley(p[0], p[1], p[2], false), now = volley(p[0], p[1], p[2], true);
            assertEquals(4, now.rpm.size());
            assertEquals(before.trace, now.trace, "the same wheel, intake and transfer, every loop");
        }
    }

    @Test
    void farStartsAt62InchesAndALostPositionIsNotFar() {
        assertTrue(!ShotTable.isFar(61.9) && ShotTable.isFar(62.1) && ShotTable.isFar(73));
        assertTrue(!ShotTable.isFar(Double.NaN) && !ShotTable.isFar(129));
        assertEquals(0, ShotTable.farExtraRpm(57), 1e-9);
        assertEquals(30, ShotTable.farExtraRpm(62), 1e-9);
        assertEquals(60, ShotTable.farExtraRpm(73), 1e-9);
        assertTrue(V2Constants.FAR_SHOT_FEED);
    }
}
