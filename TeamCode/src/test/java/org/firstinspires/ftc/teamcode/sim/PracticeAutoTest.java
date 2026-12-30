package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.auto.AutoPoses;
import org.firstinspires.ftc.teamcode.auto.PracticeAuto;
import org.firstinspires.ftc.teamcode.auto.TwoTipV2Auto;
import org.firstinspires.ftc.teamcode.auto.V2AutoBase;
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
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.function.BiConsumer;

/**
 * PracticeAuto (and so V2AutoBase, which every copy of it runs on) as a match in physics mode, RED and
 * BLUE: its steps in order, 8 pollen launched, the first cell tipped, parked in time touching nothing;
 * pinned or stalled, it still parks. A copy of the auto can copy this test.
 * Writes build/sim/practice-auto-&lt;alliance&gt;-&lt;run&gt;.rlog and .trace.csv.
 */
class PracticeAutoTest {

    static final class Run {
        BiobuzzMatch match;
        List<String> steps = new ArrayList<>();
        double parkedAtS = Double.NaN, parkStartS = Double.NaN;   // match time
        double maxTurretDeg;
        double x, y, h;
        String reason = "";
        String where;
    }

    @Test
    void runsItsStepsInOrderAndParksAsRedAndBlue() throws IOException {
        for (Alliance a : Alliance.values()) {
            Run r = run(PracticeAuto.class, a, "physics", (sim, s) -> { });
            System.out.println("PRACTICE " + r.where);
            assertEquals(Arrays.asList("INIT", "SHOOT_PRELOADS", "TO_GARDEN", "SWEEP_GARDEN", "LEAVE_GARDEN", "TO_NORTH",
                    "SHOOT_GARDEN", "PARK", "DONE"), r.steps, r.where);
            assertEquals("", r.reason, "nothing skipped or stuck: " + r.where);
            assertEquals(8, r.match.launched(), "the preloads and the garden's 4: " + r.where);
            assertEquals(1, r.match.tips(), "the preloads tip the first cell: " + r.where);
            assertParked(r, a);
        }
    }

    /** Pinned from 6 s until 1 s into the park's reserve: every drive gives up, and the park is tried until it works. */
    @Test
    void pinnedUntilTheParkReserveItStillParks() throws IOException {
        for (Alliance a : Alliance.values()) {
            double[][] held = {null};
            double until = TwoTipV2Auto.AUTO_S - TwoTipV2Auto.PARK_RESERVE_S + 1.0;
            boolean[] holding = {false};
            Run r = run(PracticeAuto.class, a, "stuck", (sim, s) -> {
                double t = s - OneTipV2AutoTest.PLAY_AT_S;
                holding[0] = t >= 6.0 && t < until;   // SET BY HAND
                if (holding[0] && held[0] == null) {
                    held[0] = new double[] {sim.drivePlant.getX(), sim.drivePlant.getY(), sim.drivePlant.getHeading()};
                    java.util.function.UnaryOperator<double[]> walls = sim.blocker;
                    sim.blocker = at -> holding[0] ? held[0].clone() : walls == null ? at : walls.apply(at);
                }
            });
            System.out.println("PRACTICE STUCK " + r.where);
            assertTrue(r.reason.contains("drive STUCK"), "a pinned drive is given up: " + r.where);
            assertParked(r, a);
        }
    }

    /** A routine that never ends is dropped at the park's reserve, everything it left on is put away, and it parks. */
    @Test
    void aRoutineThatNeverEndsStillParks() throws IOException {
        for (Alliance a : Alliance.values()) {
            double[] intakePower = {0};
            Run r = run(StallingAuto.class, a, "stall", (sim, s) -> {
                double t = s - OneTipV2AutoTest.PLAY_AT_S;
                if (t > 5 && t < 6) intakePower[0] = Math.max(intakePower[0], Math.abs(sim.intake.getPower()));
                if (t > 27) assertEquals(0.0, sim.intake.getPower(), 1e-9, "the park turns the intake off");
            });
            System.out.println("PRACTICE STALL " + r.where);
            assertTrue(intakePower[0] > 0.5, "the routine had it on: " + r.where);
            assertEquals(TwoTipV2Auto.AUTO_S - TwoTipV2Auto.PARK_RESERVE_S, r.parkStartS, 0.1, r.where);
            assertTrue(r.reason.contains("out of time"), r.where);
            assertParked(r, a);
        }
    }

    private static void assertParked(Run r, Alliance a) {
        assertTrue(r.parkedAtS < TwoTipV2Auto.AUTO_S, "parked before the end: " + r.where);
        com.pedropathing.math.Pose park = AutoPoses.of(a, V2AutoPoses.PARK);
        assertTrue(Math.hypot(r.x - park.x(), r.y - park.y()) < V2AutoMatchTest.PARKED_WITHIN_IN, "on the park spot: " + r.where);
        assertTrue(r.maxTurretDeg <= TwoTipV2Auto.AUTO_TURRET_MAX_DEG + 0.5, "turret within 90: " + r.where);
        assertTrue(r.match.unintendedContacts().isEmpty(), "touched nothing: " + r.where);
    }

    private static Run run(Class<? extends V2AutoBase> auto, Alliance a, String suffix, BiConsumer<BioHorsV2Sim, Double> perturb) throws IOException {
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
            Path rlog = new File(root, "TeamCode/build/sim/practice-auto-" + a.name().toLowerCase(Locale.ROOT)
                    + "-" + suffix + ".rlog").toPath();
            Files.createDirectories(rlog.getParent());

            Run r = new Run();
            r.match = match;
            double[] time = {0};
            StringBuilder trace = new StringBuilder("t,step,x,y,heading,turretDeg,launched\n");
            OpMode.blackboard.clear();
            OpMode.blackboard.put("biohors.alliance", a.name());
            OpModeRunner.forTeamClass(auto, sim.hardwareMap)
                    .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                    .keepBlackboard(true)
                    .tickSeconds(OneTipV2AutoTest.TICK_S)
                    .initLoopTicks(OneTipV2AutoTest.INIT_TICKS)
                    .activeTicks(OneTipV2AutoTest.ACTIVE_TICKS)
                    .eachTick(dt -> {
                        perturb.accept(sim, time[0]);
                        sim.step(dt);
                        match.step(dt);
                        time[0] += dt;
                        Object s = OpMode.blackboard.get(V2AutoBase.STATE_KEY);
                        if (s != null && (r.steps.isEmpty() || !r.steps.get(r.steps.size() - 1).equals(s))) r.steps.add((String) s);
                        if (s != null) Logger.recordOutput("Auto/State", (String) s);
                        Logger.recordOutput("Turret/deg", sim.turretDeg());
                        Logger.recordOutput("Lights/position", sim.light.getPosition());
                        double t = time[0] - OneTipV2AutoTest.PLAY_AT_S;
                        trace.append(String.format(Locale.ROOT, "%.3f,%s,%.2f,%.2f,%.4f,%.1f,%d%n", t, s,
                                sim.drivePlant.getX(), sim.drivePlant.getY(), sim.drivePlant.getHeading(), sim.turretDeg(), match.launched()));
                        if (t > 0) r.maxTurretDeg = Math.max(r.maxTurretDeg, Math.abs(sim.turretDeg()));
                        if (Double.isNaN(r.parkStartS) && "PARK".equals(s)) r.parkStartS = t;
                        if (Double.isNaN(r.parkedAtS) && "DONE".equals(s)) r.parkedAtS = t;
                    })
                    .runLogged(BioHorsSim.ROBOT_CONFIG, rlog);
            Files.write(rlog.resolveSibling("practice-auto-" + a.name().toLowerCase(Locale.ROOT) + "-" + suffix + ".trace.csv"),
                    trace.toString().getBytes(java.nio.charset.StandardCharsets.UTF_8));
            r.x = sim.drivePlant.getX();
            r.y = sim.drivePlant.getY();
            r.h = sim.drivePlant.getHeading();
            Object reason = OpMode.blackboard.get(V2AutoBase.NOTE_KEY);
            r.reason = reason == null ? "" : (String) reason;
            r.where = String.format(Locale.ROOT,
                    "%s ended at (%.1f, %.1f, %.0f deg); launched %d, scored %d, tips %d; park leg from %.2f s, parked %.2f s; "
                            + "turret max %.1f deg; note '%s'; contacts %s; steps %s",
                    a, r.x, r.y, Math.toDegrees(r.h), match.launched(), match.scored(), match.tips(),
                    r.parkStartS, r.parkedAtS, r.maxTurretDeg, r.reason, match.unintendedContacts(), r.steps);
            return r;
        } finally {
            ShotModel.GRIP_EFFICIENCY = savedGrip;
        }
    }
}
