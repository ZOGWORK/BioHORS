package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.auto.AutoPoses;
import org.firstinspires.ftc.teamcode.auto.OneTipV2Auto;
import org.firstinspires.ftc.teamcode.auto.TwoTipV2Auto;
import org.firstinspires.ftc.teamcode.auto.V2AutoPoses;
import org.firstinspires.ftc.teamcode.auto.V2ShootingZone;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.Test;
import org.psilynx.psikit.core.Logger;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Locale;
import java.util.function.BiConsumer;

/**
 * The one-tip auto (OneTipV2Auto) as a match in physics mode, RED and BLUE: the 4 preloads fly as
 * real balls at V2Constants.AUTO_SHOOTER_RPM with the V2 grip and tip the kick-off cell, then the
 * robot drives the two-tip's park leg to V2AutoPoses.PARK, across the loading zone's south tape,
 * clear of the wall, touching nothing. Writes build/sim/v2-one-tip-&lt;alliance&gt;-physics.rlog for
 * AdvantageScope (Robot_BioHORS_V2 model).
 */
class OneTipV2AutoTest {

    static final double TICK_S = OpModeRunner.DEFAULT_TICK_SECONDS;
    static final int INIT_TICKS = 25;
    static final double PLAY_AT_S = INIT_TICKS * TICK_S;
    static final int ACTIVE_TICKS = (int) Math.round(TwoTipV2Auto.AUTO_S / TICK_S);

    static final class Run {
        BiobuzzMatch match;
        double parkedAtS = Double.NaN;     // match time
        double parkStartS = Double.NaN;    // match time
        double maxTurretDeg;
        double x, y, h;
        String reason = "";
        String where;
    }

    @Test
    void tipsOnceAndParksAcrossTheSouthTapeAsRedAndBlue() throws IOException {
        for (Alliance a : Alliance.values()) {
            Run r = run(a, "physics", (sim, s) -> { });
            System.out.println("ONE TIP " + r.where);
            assertEquals(4, r.match.launched(), "the 4 preloads launched: " + r.where);
            assertEquals(1, r.match.tips(), "one tip: " + r.where);
            assertTrue(r.parkStartS < 6.0, "straight to the park after the volley: " + r.where);
            assertEquals("", r.reason, "no fail-safe on a clean run: " + r.where);
            assertParked(r, a);
        }
    }

    /** The stuck fail-safe: held still for 2 s, 0.8 s into the park leg (a defender), the park is started
     *  again from there and still ends on the spot. */
    @Test
    void heldOnTheParkLegItStartsTheParkAgainAndStillParks() throws IOException {
        for (Alliance a : Alliance.values()) {
            double[][] held = {null};
            boolean[] holding = {false};
            double[] parkFrom = {Double.NaN};
            Run r = run(a, "stuck", (sim, s) -> {
                Object state = OpMode.blackboard.get(OneTipV2Auto.STATE_KEY);
                if (Double.isNaN(parkFrom[0]) && "TO_PARK".equals(state)) parkFrom[0] = s;
                // 0.8 s into the park leg, for 2 s. SET BY HAND.
                holding[0] = !Double.isNaN(parkFrom[0]) && s >= parkFrom[0] + 0.8 && s < parkFrom[0] + 2.8;
                if (holding[0] && held[0] == null) {
                    held[0] = new double[] {sim.drivePlant.getX(), sim.drivePlant.getY(), sim.drivePlant.getHeading()};
                    java.util.function.UnaryOperator<double[]> walls = sim.blocker;
                    sim.blocker = at -> holding[0] ? held[0].clone() : walls == null ? at : walls.apply(at);
                }
            });
            System.out.println("ONE TIP STUCK " + r.where);
            assertTrue(held[0] != null, "was held on the park leg: " + r.where);
            assertTrue(r.reason.contains("stuck"), "the stuck park was started again: " + r.where);
            assertEquals(1, r.match.tips(), "one tip: " + r.where);
            assertParked(r, a);
        }
    }

    private static void assertParked(Run r, Alliance a) {
        assertTrue(r.parkedAtS < TwoTipV2Auto.AUTO_S, "parked before the end: " + r.where);
        assertTrue(r.maxTurretDeg <= TwoTipV2Auto.AUTO_TURRET_MAX_DEG + 0.5, "turret within 90: " + r.where);
        com.pedropathing.math.Pose park = AutoPoses.of(a, V2AutoPoses.PARK);
        assertTrue(Math.hypot(r.x - park.x(), r.y - park.y()) < V2AutoMatchTest.PARKED_WITHIN_IN, "on the park spot: " + r.where);
        assertTrue(r.match.unintendedContacts().isEmpty(), "touched nothing: " + r.where);
        // Across the zone's south tape line, a frame corner in the zone, clear of the west wall (RED frame).
        double sgn = a == Alliance.RED ? 1 : -1, c = Math.cos(r.h), s = Math.sin(r.h);
        int cornersIn = 0;
        double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY, nearestWall = Double.POSITIVE_INFINITY;
        for (double[] k : new double[][] {{V2AutoPoses.FRONT_IN, 1}, {V2AutoPoses.FRONT_IN, -1},
                {-V2AutoPoses.BACK_IN, 1}, {-V2AutoPoses.BACK_IN, -1}}) {
            double l = k[1] * V2AutoPoses.HALF_WIDTH_IN;
            double cx = sgn * (r.x + k[0] * c - l * s), cy = sgn * (r.y + k[0] * s + l * c);
            if (V2AutoMatchTest.inLoadingZone(cx, cy)) cornersIn++;
            minY = Math.min(minY, cy);
            maxY = Math.max(maxY, cy);
            nearestWall = Math.min(nearestWall, cx - V2AutoPoses.LOADING_ZONE_MIN_X);
        }
        assertTrue(cornersIn >= 1, "a frame corner in the loading zone: " + r.where);
        assertTrue(minY < V2AutoPoses.LOADING_ZONE_MIN_Y && maxY > V2AutoPoses.LOADING_ZONE_MIN_Y,
                String.format(Locale.ROOT, "across the zone's south tape line, y %.1f..%.1f: %s", minY, maxY, r.where));
        assertTrue(nearestWall >= 0.5, String.format(Locale.ROOT, "%.2f in from the wall: %s", nearestWall, r.where));
    }

    private static Run run(Alliance a, String suffix, BiConsumer<BioHorsV2Sim, Double> perturb) throws IOException {
        double savedGrip = ShotModel.GRIP_EFFICIENCY;
        ShotModel.GRIP_EFFICIENCY = ShotModel.V2_GRIP_EFFICIENCY;   // the V2 shooter's grip (from the robot)
        try {
            File root = StateMachineAutoMatchTest.projectRoot();
            File assets = new File(root, "TeamCode/src/main/assets/autos");
            BioHorsV2Sim sim = new BioHorsV2Sim();
            BiobuzzMatch match = new BiobuzzMatch(sim, StateMachineAutoMatchTest.readJson(new File(assets, "biobuzz.field.json")),
                    StateMachineAutoMatchTest.readJson(new File(assets, "robot-v2.json")), a == Alliance.RED, TwoTipV2Auto.PRELOAD)
                    .flowerBarReach(V2AutoMatchTest.FRAME_FRONT_IN, V2AutoMatchTest.BAR_TIP_IN)
                    .scoringSpot(pose -> V2ShootingZone.inAnyZone(a, pose));
            match.usePhysics();
            com.pedropathing.math.Pose start = AutoPoses.of(a, V2AutoPoses.START);
            sim.placeAt(start.x(), start.y(), start.heading());
            Path rlog = new File(root, "TeamCode/build/sim/v2-one-tip-" + a.name().toLowerCase(Locale.ROOT)
                    + "-" + suffix + ".rlog").toPath();
            Files.createDirectories(rlog.getParent());

            Run r = new Run();
            r.match = match;
            double[] time = {0};
            OpMode.blackboard.clear();
            OpMode.blackboard.put("biohors.alliance", a.name());
            OpModeRunner.forTeamClass(OneTipV2Auto.class, sim.hardwareMap)
                    .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                    .keepBlackboard(true)
                    .tickSeconds(TICK_S)
                    .initLoopTicks(INIT_TICKS)
                    .activeTicks(ACTIVE_TICKS)
                    .eachTick(dt -> {
                        perturb.accept(sim, time[0]);
                        sim.step(dt);
                        match.step(dt);
                        time[0] += dt;
                        Object s = OpMode.blackboard.get(OneTipV2Auto.STATE_KEY);
                        if (s != null) Logger.recordOutput("Auto/State", (String) s);
                        Logger.recordOutput("Turret/deg", sim.turretDeg());
                        Logger.recordOutput("Lights/position", sim.light.getPosition());
                        double t = time[0] - PLAY_AT_S;
                        if (t > 0) r.maxTurretDeg = Math.max(r.maxTurretDeg, Math.abs(sim.turretDeg()));
                        if (Double.isNaN(r.parkStartS) && "TO_PARK".equals(s)) r.parkStartS = t;
                        if (Double.isNaN(r.parkedAtS) && "DONE".equals(s)) r.parkedAtS = t;
                    })
                    .runLogged(BioHorsSim.ROBOT_CONFIG, rlog);
            r.x = sim.drivePlant.getX();
            r.y = sim.drivePlant.getY();
            r.h = sim.drivePlant.getHeading();
            Object reason = OpMode.blackboard.get(OneTipV2Auto.PARK_REASON_KEY);
            r.reason = reason == null ? "" : (String) reason;
            r.where = String.format(Locale.ROOT,
                    "%s ended at (%.1f, %.1f, %.0f deg); launched %d, scored %d, tips %d; park leg from %.2f s, parked %.2f s; "
                            + "turret max %.1f deg; reason '%s'; contacts %s",
                    a, r.x, r.y, Math.toDegrees(r.h), match.launched(), match.scored(), match.tips(),
                    r.parkStartS, r.parkedAtS, r.maxTurretDeg, r.reason, match.unintendedContacts());
            return r;
        } finally {
            ShotModel.GRIP_EFFICIENCY = savedGrip;
        }
    }
}
