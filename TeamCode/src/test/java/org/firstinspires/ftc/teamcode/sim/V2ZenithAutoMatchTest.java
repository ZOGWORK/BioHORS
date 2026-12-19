package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.auto.AutoPoses;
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

/**
 * The proof that Zenith autos run on the V2 robot: autos/v2-one-tip.auto.json (RED) and its -blue
 * mirror, deployed to the APK's assets, played by Zenith's Ivy runtime through
 * zenith/BioHorsV2ZenithRobot (the same OpMode `zenith deploy` writes, SimV2ZenithAuto), as a
 * match in physics mode on the V2 sim. The 4 preloads fly as real balls and tip the kick-off cell,
 * then the robot drives OneTipV2Auto's park leg to V2AutoPoses.PARK, touching nothing.
 * Writes build/sim/v2-zenith-one-tip-&lt;alliance&gt;.rlog for AdvantageScope.
 */
class V2ZenithAutoMatchTest {

    static final double TICK_S = OpModeRunner.DEFAULT_TICK_SECONDS;
    static final int INIT_TICKS = 25;
    static final double PLAY_AT_S = INIT_TICKS * TICK_S;
    static final int ACTIVE_TICKS = (int) Math.round(TwoTipV2Auto.AUTO_S / TICK_S);

    static final class Run {
        BiobuzzMatch match;
        double doneAtS = Double.NaN;    // match time the routine finished
        double maxTurretDeg;
        int launched;
        double x, y, h;
        Object handoffAlliance;    // what the TeleOp will read (PoseHandoff), set only by the auto's stop
        double[] handoffPose;
        String where;
    }

    @Test
    void theV2OneTipZenithAutoTipsOnceAndParksAsRedAndBlue() throws IOException {
        for (Alliance a : Alliance.values()) {
            Run r = run(a);
            System.out.println("V2 ZENITH ONE TIP " + r.where);
            assertEquals(4, r.launched, "the robot fed the 4 preloads: " + r.where);
            assertEquals(4, r.match.launched(), "the 4 preloads left the shooter: " + r.where);
            assertEquals(1, r.match.tips(), "one tip: " + r.where);
            assertTrue(r.doneAtS < TwoTipV2Auto.AUTO_S, "the routine finished inside the auto: " + r.where);
            assertTrue(r.maxTurretDeg <= TwoTipV2Auto.AUTO_TURRET_MAX_DEG + 0.5, "turret within 90: " + r.where);
            com.pedropathing.math.Pose park = AutoPoses.of(a, V2AutoPoses.PARK);
            assertTrue(Math.hypot(r.x - park.x(), r.y - park.y()) < V2AutoMatchTest.PARKED_WITHIN_IN,
                    "on the park spot: " + r.where);
            assertTrue(r.match.unintendedContacts().isEmpty(), "touched nothing: " + r.where);
            // The TeleOp gets this alliance and the parked pose (PoseHandoff), from the auto file's alliance.
            assertEquals(a.name(), r.handoffAlliance, "the alliance handed to the TeleOp: " + r.where);
            assertTrue(r.handoffPose != null && Math.hypot(r.handoffPose[0] - park.x(), r.handoffPose[1] - park.y())
                    < V2AutoMatchTest.PARKED_WITHIN_IN, "the pose handed to the TeleOp is the park: " + r.where);
        }
    }

    private static Run run(Alliance a) throws IOException {
        double savedGrip = ShotModel.GRIP_EFFICIENCY;
        ShotModel.GRIP_EFFICIENCY = ShotModel.V2_GRIP_EFFICIENCY;   // the V2 shooter's grip (from the robot)
        try {
            File root = StateMachineAutoMatchTest.projectRoot();
            File assets = new File(root, "TeamCode/src/main/assets/autos");
            String auto = a == Alliance.RED ? "v2-one-tip" : "v2-one-tip-blue";
            BioHorsV2Sim sim = new BioHorsV2Sim();
            BiobuzzMatch match = new BiobuzzMatch(sim, StateMachineAutoMatchTest.readJson(new File(assets, "biobuzz.field.json")),
                    StateMachineAutoMatchTest.readJson(new File(assets, "robot-v2.json")), a == Alliance.RED, TwoTipV2Auto.PRELOAD)
                    .flowerBarReach(V2AutoMatchTest.FRAME_FRONT_IN, V2AutoMatchTest.BAR_TIP_IN)
                    .scoringSpot(pose -> V2ShootingZone.inAnyZone(a, pose));
            match.usePhysics();
            com.pedropathing.math.Pose start = AutoPoses.of(a, V2AutoPoses.START);
            sim.placeAt(start.x(), start.y(), start.heading());
            Path rlog = new File(root, "TeamCode/build/sim/v2-zenith-one-tip-"
                    + a.name().toLowerCase(Locale.ROOT) + ".rlog").toPath();
            Files.createDirectories(rlog.getParent());

            Run r = new Run();
            r.match = match;
            double[] time = {0};
            OpMode.blackboard.clear();
            OpMode.blackboard.put(SimV2ZenithAuto.AUTO, auto);
            OpMode.blackboard.put(SimV2ZenithAuto.SOURCE_DIR, assets.getPath());
            OpModeRunner.forTeamClass(SimV2ZenithAuto.class, sim.hardwareMap)
                    .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING, "org.horizon36596.zenith.")
                    .keepBlackboard(true)
                    .tickSeconds(TICK_S)
                    .initLoopTicks(INIT_TICKS)
                    .activeTicks(ACTIVE_TICKS)
                    .eachTick(dt -> {
                        sim.step(dt);
                        match.step(dt);
                        time[0] += dt;
                        Object routine = OpMode.blackboard.get(SimV2ZenithAuto.ROUTINE);
                        if (routine != null) Logger.recordOutput("Zenith/routine", (String) routine);
                        Logger.recordOutput("Turret/deg", sim.turretDeg());
                        double t = time[0] - PLAY_AT_S;
                        if (t > 0) r.maxTurretDeg = Math.max(r.maxTurretDeg, Math.abs(sim.turretDeg()));
                        if (Double.isNaN(r.doneAtS) && "DONE".equals(routine)) r.doneAtS = t;
                    })
                    .runLogged(BioHorsSim.ROBOT_CONFIG, rlog);
            Object launched = OpMode.blackboard.get(SimV2ZenithAuto.LAUNCHED);
            r.launched = launched == null ? -1 : (Integer) launched;
            r.handoffAlliance = OpMode.blackboard.get("biohors.alliance");   // PoseHandoff's key
            r.handoffPose = (double[]) OpMode.blackboard.get("biohors.pose");
            r.x = sim.drivePlant.getX();
            r.y = sim.drivePlant.getY();
            r.h = sim.drivePlant.getHeading();
            r.where = String.format(Locale.ROOT,
                    "%s ended at (%.1f, %.1f, %.0f deg); fed %d, launched %d, scored %d, tips %d; routine done %.2f s; "
                            + "turret max %.1f deg; handed off %s; contacts %s",
                    a, r.x, r.y, Math.toDegrees(r.h), r.launched, match.launched(), match.scored(), match.tips(),
                    r.doneAtS, r.maxTurretDeg, r.handoffAlliance, match.unintendedContacts());
            return r;
        } finally {
            ShotModel.GRIP_EFFICIENCY = savedGrip;
        }
    }
}
