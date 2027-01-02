package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.horizon36596.simloop.loop.RunResult;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * V2Constants.SHOT_MAP_ENABLED on: the real V2TeleOp in sim, in turret mode, reads a table the Shot Lab built from six
 * saved spots (built, checked and exported as the Lab's Export button does) and scores both pollen of a volley from
 * each spot, real balls into the physics hive. Two of the spots are where today's Comp TeleOp table has the least room
 * (the Lab's heat map, ShotLabTest.todaysRoomIsPrinted): the far corner and the side near the hive.
 *
 * <p>The spots' speeds are in this sim's rpm (grip ShotModel.V2_GRIP_EFFICIENCY, the sim shooter's), the hood fixed at
 * 21 deg (DesignedHood makes the sim hood go where it is sent). Replays: build/sim/shot-map-&lt;spot&gt;.rlog.
 */
class ShotMapOnSimTest {

    /** Robot centres (turret pivots 0.21 in behind); the last two are today's least-room spots. */
    static final double[][] SPOTS = {{-40, -50}, {-30, -56}, {-50, -42}, {-46, -60}, {-58, -58}, {-56, -34}};

    @AfterEach
    void clear() {
        OpMode.blackboard.clear();
    }

    /** The table for the robot from spots at SPOTS, as the Lab builds it: refused (null) if any point misses. */
    static String table(List<String> missesOut) {
        List<ShotSpots.Spot> spots = new ArrayList<>();
        for (int i = 0; i < SPOTS.length; i++) {
            double[] s = SPOTS[i];
            double h = heading(s);
            spots.add(ShotSpotsTest.bestSpot(s[0] - 0.21 * Math.cos(h), s[1] - 0.21 * Math.sin(h), ShotModel.V2_GRIP_EFFICIENCY, "S" + (i + 1)));
        }
        List<ShotSpots.Point> t = ShotSpots.build(spots);
        List<String> misses = ShotSpots.check(t, ShotModel.V2_GRIP_EFFICIENCY, 0);
        missesOut.addAll(misses);
        return misses.isEmpty() ? ShotSpots.export(t, "ShotMapOnSimTest") : null;
    }

    /** Facing the cell, so the turret sits near forward. */
    static double heading(double[] s) {
        double[] c = FieldTargets.cellAimPoint(Alliance.RED, FieldTargets.Cell.SOUTH);
        return Math.atan2(c[1] - s[1], c[0] - s[0]);
    }

    @Test
    void theTeleopScoresFromEverySpotWithTheLabsTable() throws IOException {
        List<String> misses = new ArrayList<>();
        String map = table(misses);
        assertTrue(misses.isEmpty(), "the Lab refuses this table: " + misses);
        for (int i = 0; i < SPOTS.length; i++) {
            double scored = teleop("s" + (i + 1), SPOTS[i][0], SPOTS[i][1], heading(SPOTS[i]), map);
            assertEquals(2.0, scored, 1e-9, "spot " + (i + 1) + " at " + SPOTS[i][0] + ", " + SPOTS[i][1]);
        }
    }

    /** V2TeleOp, switch on, parked here with 2 pollen: Y, and returns how many went in. */
    static double teleop(String name, double x, double y, double h, String map) throws IOException {
        double savedGrip = ShotModel.GRIP_EFFICIENCY;
        ShotModel.GRIP_EFFICIENCY = ShotModel.V2_GRIP_EFFICIENCY;
        try {
            OpMode.blackboard.clear();
            BioHorsV2Sim sim = new BioHorsV2Sim();
            sim.adjustableHood = true;
            V2TeleOpSimTest.startAt(sim, x, y, h);
            OpMode.blackboard.put(ConfiguredV2TeleOp.SHOT_TABLE, true);
            OpMode.blackboard.put(ConfiguredV2TeleOp.SHOT_MAP, true);
            OpMode.blackboard.put(ConfiguredV2TeleOp.SHOT_MAP_TEXT, map);
            OpMode.blackboard.put(ConfiguredV2TeleOp.DESIGNED_HOOD, true);
            OpMode.blackboard.put(ConfiguredV2TeleOp.TWO_MOTORS, true);
            OpMode.blackboard.put(ConfiguredV2TeleOp.VOLLEY_BOOST_RPM, 0.0);   // the sim flywheel has no per-shot dip
            File root = PhysicsTipDemoTest.projectRoot();
            File assets = new File(root, "TeamCode/src/main/assets/autos");
            BiobuzzMatch match = new BiobuzzMatch(sim, PhysicsTipDemoTest.readJson(new File(assets, "biobuzz.field.json")),
                    PhysicsTipDemoTest.readJson(new File(assets, "robot-v2.json")), true, 2).usePhysics();
            Path rlog = new File(root, "TeamCode/build/sim/shot-map-" + name + ".rlog").toPath();
            Files.createDirectories(rlog.getParent());
            double[] atShot = {Double.NaN, Double.NaN};
            OpModeRunner.forTeamClass(ConfiguredV2TeleOp.CLASS, sim.hardwareMap)
                    .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                    .keepBlackboard(true)
                    .initLoopTicks(25)
                    .activeTicks(400)
                    .gamepads((p, t, g1, g2) -> g1.y = p == OpModePhase.ACTIVE && t >= 50 && t < 53)
                    .eachTick(dt -> {
                        sim.step(dt);
                        match.step(dt);
                        if (Double.isNaN(atShot[0]) && match.launched() > 0) {
                            atShot[0] = sim.hoodDeg();
                            atShot[1] = sim.shooterRpm();
                        }
                    })
                    .runLogged(BioHorsSim.ROBOT_CONFIG, rlog);
            RunResult run = RunResult.fromRlog("shot-map-" + name, rlog, 100);
            double scored = run.finalValue("RealOutputs/Match/scored");
            System.out.printf(Locale.ROOT, "SHOTMAP %s (%.0f, %.0f): hood %.1f deg, %.0f rpm at the first shot, scored %.0f of 2%n", name, x, y,
                    atShot[0], atShot[1], scored);
            assertEquals(21.0, atShot[0], 0.7, name + ": the map's hood (0.6 deg is the servo's deadband)");
            return scored;
        } finally {
            ShotModel.GRIP_EFFICIENCY = savedGrip;
        }
    }
}
