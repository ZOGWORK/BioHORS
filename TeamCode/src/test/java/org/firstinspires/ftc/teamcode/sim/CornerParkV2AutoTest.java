package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.auto.AutoPoses;
import org.firstinspires.ftc.teamcode.auto.CornerParkV2Auto;
import org.firstinspires.ftc.teamcode.auto.V2AutoPoses;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Locale;

/**
 * The park-only auto (CornerParkV2Auto) as a match, RED and BLUE: from the corner left of the
 * loading zone it strafes right and parks across the zone's left (north, for RED) tape line, clear
 * of the wall, touching nothing on the way. Writes build/sim/v2-corner-park-&lt;alliance&gt;.rlog for
 * AdvantageScope (Robot_BioHORS_V2 model).
 */
class CornerParkV2AutoTest {

    static final double TICK_S = OpModeRunner.DEFAULT_TICK_SECONDS;
    static final int INIT_TICKS = 25;
    static final int ACTIVE_TICKS = (int) Math.round(30.0 / TICK_S);
    /** Parked well before the end (it takes about 1.5 s): within this of PLAY, seconds. SET BY HAND. */
    static final double PARKED_BY_S = 8.0;

    @Test
    void itStrafesFromTheCornerAndParksAcrossTheLeftTapeLine() throws IOException {
        for (Alliance a : Alliance.values()) {
            File root = StateMachineAutoMatchTest.projectRoot();
            File assets = new File(root, "TeamCode/src/main/assets/autos");
            BioHorsV2Sim sim = new BioHorsV2Sim();
            BiobuzzMatch match = new BiobuzzMatch(sim, StateMachineAutoMatchTest.readJson(new File(assets, "biobuzz.field.json")),
                    StateMachineAutoMatchTest.readJson(new File(assets, "robot-v2.json")), a == Alliance.RED, 4)
                    .flowerBarReach(V2AutoMatchTest.FRAME_FRONT_IN, V2AutoMatchTest.BAR_TIP_IN);
            com.pedropathing.math.Pose start = AutoPoses.of(a, V2AutoPoses.CORNER_START);
            sim.placeAt(start.x(), start.y(), start.heading());
            Path rlog = new File(root, "TeamCode/build/sim/v2-corner-park-" + a.name().toLowerCase(Locale.ROOT) + ".rlog").toPath();
            Files.createDirectories(rlog.getParent());

            double[] time = {0}, parkedAt = {Double.NaN}, maxTurn = {0};
            OpMode.blackboard.clear();
            OpMode.blackboard.put("biohors.alliance", a.name());
            OpModeRunner.forTeamClass(CornerParkV2Auto.class, sim.hardwareMap)
                    .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                    .keepBlackboard(true)
                    .tickSeconds(TICK_S)
                    .initLoopTicks(INIT_TICKS)
                    .activeTicks(ACTIVE_TICKS)
                    .eachTick(dt -> {
                        sim.step(dt);
                        match.step(dt);
                        time[0] += dt;
                        if (Double.isNaN(parkedAt[0]) && "PARKED".equals(OpMode.blackboard.get(CornerParkV2Auto.STATE_KEY))) {
                            parkedAt[0] = time[0] - INIT_TICKS * TICK_S;
                        }
                        maxTurn[0] = Math.max(maxTurn[0], Math.abs(Math.IEEEremainder(sim.drivePlant.getHeading() - start.heading(), 2 * Math.PI)));
                    })
                    .runLogged(BioHorsSim.ROBOT_CONFIG, rlog);

            double x = sim.drivePlant.getX(), y = sim.drivePlant.getY(), h = sim.drivePlant.getHeading();
            String where = String.format(Locale.ROOT, "%s ended at (%.1f, %.1f, %.0f deg), parked at %.2f s; contacts %s",
                    a, x, y, Math.toDegrees(h), parkedAt[0], match.unintendedContacts());
            System.out.println("CORNER PARK " + where);
            assertTrue(parkedAt[0] <= PARKED_BY_S, "parked well before the end: " + where);
            com.pedropathing.math.Pose park = AutoPoses.of(a, V2AutoPoses.CORNER_PARK);
            assertTrue(Math.hypot(x - park.x(), y - park.y()) < V2AutoMatchTest.PARKED_WITHIN_IN, "on the park spot: " + where);
            assertTrue(maxTurn[0] < Math.toRadians(5), "strafed without turning: " + Math.toDegrees(maxTurn[0]) + " deg; " + where);
            assertTrue(match.unintendedContacts().isEmpty(), "touched nothing: " + where);
            assertEquals(0, match.launched(), "no shots");

            // Across the zone's LEFT (north, RED) tape line, a frame corner in the zone, clear of the wall.
            double sgn = a == Alliance.RED ? 1 : -1, c = Math.cos(h), s = Math.sin(h);
            int cornersIn = 0;
            double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY, nearestWall = Double.POSITIVE_INFINITY;
            for (double[] k : new double[][] {{V2AutoPoses.FRONT_IN, 1}, {V2AutoPoses.FRONT_IN, -1},
                    {-V2AutoPoses.BACK_IN, 1}, {-V2AutoPoses.BACK_IN, -1}}) {
                double l = k[1] * V2AutoPoses.HALF_WIDTH_IN;
                double cx = sgn * (x + k[0] * c - l * s), cy = sgn * (y + k[0] * s + l * c);
                if (V2AutoMatchTest.inLoadingZone(cx, cy)) cornersIn++;
                minY = Math.min(minY, cy);
                maxY = Math.max(maxY, cy);
                nearestWall = Math.min(nearestWall, cx - V2AutoPoses.LOADING_ZONE_MIN_X);
            }
            assertTrue(cornersIn >= 1, "a frame corner in the loading zone: " + where);
            assertTrue(minY < V2AutoPoses.LOADING_ZONE_MAX_Y && maxY > V2AutoPoses.LOADING_ZONE_MAX_Y,
                    String.format(Locale.ROOT, "across the zone's left (north) tape line, y %.1f..%.1f: %s", minY, maxY, where));
            assertTrue(nearestWall >= 0.5, String.format(Locale.ROOT, "%.2f in from the wall: %s", nearestWall, where));
        }
    }
}
