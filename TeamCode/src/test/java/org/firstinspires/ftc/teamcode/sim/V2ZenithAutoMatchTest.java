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
import org.horizon36596.simloop.sim.RlogDecodedCompare;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.horizon36596.zenith.Json;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import org.psilynx.psikit.core.Logger;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.StandardCopyOption;
import java.nio.file.Path;
import java.util.List;
import java.util.Locale;

/**
 * The proof that Zenith autos run on the V2 robot: autos/v2-one-tip.auto.json (RED) and its -blue
 * mirror, deployed to the APK's assets, played by Zenith's Ivy runtime through
 * zenith/BioHorsV2ZenithRobot (the same OpMode `zenith deploy` writes, SimV2ZenithAuto), as a
 * match in physics mode on the V2 sim. The 4 preloads fly as real balls and tip the kick-off cell,
 * then the robot drives OneTipV2Auto's park route (without its early braking and stuck retry) to
 * V2AutoPoses.PARK, touching nothing.
 * Writes build/sim/v2-zenith-one-tip-&lt;alliance&gt;.rlog for AdvantageScope.
 */
class V2ZenithAutoMatchTest {

    static final double TICK_S = OpModeRunner.DEFAULT_TICK_SECONDS;
    static final int INIT_TICKS = 25;   // SET BY HAND: 0.5 s of INIT, as OneTipV2AutoTest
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
        boolean traceWritten;      // build/sim/<auto>.trace.json, for `zenith sim`
        String where;
        Path rlog;
    }

    @Test
    void theV2OneTipZenithAutoTipsOnceAndParksAsRedAndBlue() throws IOException {
        Run firstRed = null;
        for (Alliance a : Alliance.values()) {
            Run r = run(a);
            if (a == Alliance.RED) firstRed = r;
            System.out.println("V2 ZENITH ONE TIP " + r.where);
            assertEquals(4, r.launched, "the robot fed the 4 preloads: " + r.where);
            assertEquals(4, r.match.launched(), "the 4 preloads left the shooter: " + r.where);
            assertEquals(4, r.match.scored(), "the 4 preloads landed in the cell: " + r.where);
            assertEquals(1, r.match.tips(), "one tip: " + r.where);
            assertTrue(r.doneAtS < TwoTipV2Auto.AUTO_S, "the routine finished inside the auto: " + r.where);
            // No turret-limit check here: this route's up cell is straight ahead of the start, so the turret
            // stays near 0 and a +-90 deg check could not fail. V2AutoMatchTest checks the limit on the two-tip.
            com.pedropathing.math.Pose park = AutoPoses.of(a, V2AutoPoses.PARK);
            assertTrue(Math.hypot(r.x - park.x(), r.y - park.y()) < V2AutoMatchTest.PARKED_WITHIN_IN,
                    "on the park spot: " + r.where);
            assertTrue(r.match.unintendedContacts().isEmpty(), "touched nothing: " + r.where);
            assertTrue(r.traceWritten, "wrote the Zenith trace for `zenith sim`: " + r.where);
            // Belief against truth: the follower's pose at the stop (what the TeleOp gets) is where the robot is.
            // SET FROM SIM threshold: they agree to well under 1 in on this route.
            assertTrue(r.handoffPose != null && Math.hypot(r.handoffPose[0] - r.x, r.handoffPose[1] - r.y) < 1.0,
                    "the robot's belief is where it really is: " + r.where);
            // The TeleOp gets this alliance and the parked pose (PoseHandoff), from the auto file's alliance.
            assertEquals(a.name(), r.handoffAlliance, "the alliance handed to the TeleOp: " + r.where);
            assertTrue(r.handoffPose != null && Math.hypot(r.handoffPose[0] - park.x(), r.handoffPose[1] - park.y())
                    < V2AutoMatchTest.PARKED_WITHIN_IN, "the pose handed to the TeleOp is the park: " + r.where);
        }
        // The sim is deterministic: RED again logs the same, value for value (decoded RLOGs compared).
        Run again = run(Alliance.RED, "v2-one-tip", new File(StateMachineAutoMatchTest.projectRoot(),
                "TeamCode/src/main/assets/autos"), "v2-zenith-one-tip-red-again");
        List<RlogDecodedCompare.Mismatch> diff = RlogDecodedCompare.compare(firstRed.rlog, again.rlog);
        assertTrue(diff.isEmpty(), "two RED runs logged differently: " + RlogDecodedCompare.summarise(diff));
        assertEquals(firstRed.where, again.where, "RED run twice must come out the same");
    }

    /**
     * A path step cut short by its timeoutS holds where it gave up: the follower does not go on
     * chasing the path after the routine has moved on (BioHorsV2ZenithRobot.followPath). The auto is
     * v2-one-tip with a timeoutS of 1 s added to its park leg (the real file has none, so the park is never
     * given up; 1 s is SET BY HAND for this test, not a robot number: well short of the ~3 s leg),
     * written next to copies of the deployed robot, field and waypoint files. The match runs the full
     * 30 s, so a follower left chasing the path would reach the park long after the routine ended.
     */
    @Test
    void aPathStepCutShortByItsTimeoutHoldsWhereItGaveUp() throws IOException {
        File root = StateMachineAutoMatchTest.projectRoot();
        File assets = new File(root, "TeamCode/src/main/assets/autos");
        File dir = new File(root, "TeamCode/build/sim/zenith-timeout");
        Files.createDirectories(dir.toPath());
        for (String f : new String[] {"robot-v2.json", "biobuzz.field.json", "waypoints.json"}) {
            Files.copy(new File(assets, f).toPath(), new File(dir, f).toPath(), StandardCopyOption.REPLACE_EXISTING);
        }
        String auto = new String(Files.readAllBytes(new File(assets, "v2-one-tip.auto.json").toPath()), StandardCharsets.UTF_8);
        String cut = auto.replace("\"name\": \"v2-one-tip\"", "\"name\": \"timeout-hold\"")
                .replace("\"speedFraction\": 1.0,", "\"speedFraction\": 1.0, \"timeoutS\": 1.0,");
        assertTrue(cut.contains("\"timeout-hold\"") && cut.contains("\"timeoutS\": 1.0") && !auto.contains("\"timeoutS\":"),
                "a 1 s timeoutS was added to v2-one-tip's park leg, which has none");
        Files.write(new File(dir, "timeout-hold.auto.json").toPath(), cut.getBytes(StandardCharsets.UTF_8));

        Run r = run(Alliance.RED, "timeout-hold", dir, "v2-zenith-timeout-hold-red");
        System.out.println("V2 ZENITH TIMEOUT " + r.where);
        assertTrue(r.doneAtS < TwoTipV2Auto.AUTO_S, "the routine finished (the cut leg ended it): " + r.where);
        com.pedropathing.math.Pose park = AutoPoses.of(Alliance.RED, V2AutoPoses.PARK);
        com.pedropathing.math.Pose start = AutoPoses.of(Alliance.RED, V2AutoPoses.START);
        double toPark = Math.hypot(r.x - park.x(), r.y - park.y());
        // Test thresholds, SET FROM SIM: the cut leg holds about 71 in from the park and 30 in from the
        // start; a follower left chasing the path ends within 1 in of the park.
        assertTrue(toPark > 30.0, String.format(Locale.ROOT,
                "held where the timeout cut the leg, not driven on to the park (%.1f in from it): %s", toPark, r.where));
        assertTrue(Math.hypot(r.x - start.x(), r.y - start.y()) > 5.0, "the leg did move before it was cut: " + r.where);
    }

    /**
     * `zenith sim <auto>` (zenith.json's sim.command) passes -Dzenith.auto=<auto>: this runs that
     * deployed auto, on the alliance its file names, and writes its trace. Skipped without the property.
     */
    @Test
    void theAutoZenithSimNamesRunsAndWritesItsTrace() throws IOException {
        String auto = System.getProperty("zenith.auto");
        Assumptions.assumeTrue(auto != null && !auto.isEmpty(), "only for `zenith sim` (-Dzenith.auto)");
        File assets = new File(StateMachineAutoMatchTest.projectRoot(), "TeamCode/src/main/assets/autos");
        Alliance a = Alliance.valueOf(StateMachineAutoMatchTest.readJson(new File(assets, auto + ".auto.json")).str("alliance"));
        Run r = run(a, auto, assets, "v2-zenith-" + auto);
        System.out.println("V2 ZENITH SIM " + auto + " " + r.where);
        assertTrue(r.doneAtS < TwoTipV2Auto.AUTO_S, "the routine finished inside the auto: " + r.where);
        assertTrue(r.traceWritten, "wrote " + auto + ".trace.json for `zenith sim`: " + r.where);
    }

    private static Run run(Alliance a) throws IOException {
        File assets = new File(StateMachineAutoMatchTest.projectRoot(), "TeamCode/src/main/assets/autos");
        return run(a, a == Alliance.RED ? "v2-one-tip" : "v2-one-tip-blue", assets,
                "v2-zenith-one-tip-" + a.name().toLowerCase(Locale.ROOT));
    }

    private static Run run(Alliance a, String auto, File source, String rlogName) throws IOException {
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
            // The robot stands where the auto file starts it (Zenith sets the follower's pose from the same).
            Json start = StateMachineAutoMatchTest.readJson(new File(source, auto + ".auto.json")).get("start").get("pose");
            if (start.has("ref")) {   // a start written as a waypoint: its pose is in the folder's waypoints.json
                start = StateMachineAutoMatchTest.readJson(new File(source, "waypoints.json")).get("waypoints").get(start.str("ref"));
            }
            sim.placeAt(start.get("xIn").num(), start.get("yIn").num(), start.get("headingRad").num());
            Path rlog = new File(root, "TeamCode/build/sim/" + rlogName + ".rlog").toPath();
            Files.createDirectories(rlog.getParent());

            Run r = new Run();
            r.match = match;
            r.rlog = rlog;
            double[] time = {0};
            OpMode.blackboard.clear();
            OpMode.blackboard.put(SimV2ZenithAuto.AUTO, auto);
            OpMode.blackboard.put(SimV2ZenithAuto.SOURCE_DIR, source.getPath());
            // `zenith sim <auto>` (zenith.json sim.command) reads TeamCode/build/sim/<auto>.trace.json.
            File traceFile = new File(root, "TeamCode/build/sim/" + auto + ".trace.json");
            Files.deleteIfExists(traceFile.toPath());
            OpMode.blackboard.put(SimV2ZenithAuto.TRACE_FILE, traceFile.getPath());
            OpMode.blackboard.put(SimV2ZenithAuto.TICK_S, TICK_S);
            OpMode.blackboard.put(SimV2ZenithAuto.DRIVE_PLANT, sim.drivePlant);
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
            r.traceWritten = traceFile.isFile();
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
