package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.function.Consumer;

/**
 * With V2Constants.SHOT_MAP_ENABLED off (the default), the Comp TeleOp does exactly what it did at the base commit,
 * 455ea3a: every motor power and servo position, every loop, through a scripted drive, turret aim, volley and intake,
 * matches a trace written by this same run on that commit (TeamCode/src/test/resources/shotmap/). A shot map being
 * there changes nothing while the switch is off. Rewrite the trace only on purpose: environment variable SIM_WRITE_TRACE=true.
 */
class ShotMapOffTest {

    static final Path TRACE = new File(PhysicsTipDemoTest.projectRoot(), "TeamCode/src/test/resources/shotmap/teleop-trace-455ea3a.csv").toPath();

    @AfterEach
    void clear() {
        OpMode.blackboard.clear();
    }

    /** The run: RED, turret mode, 400 loops. {@code setUp} adds to the blackboard before it starts. */
    static List<String> trace(Consumer<Map<String, Object>> setUp) {
        OpMode.blackboard.clear();   // a run leaves the turret's angle for the next OpMode, as on the robot
        BioHorsV2Sim sim = new BioHorsV2Sim();
        V2TeleOpSimTest.startAt(sim, -40.0, -50.0, 0.3);
        setUp.accept(OpMode.blackboard);
        List<String> out = new ArrayList<>();
        out.add("tick,shooter,shooter2,turret,hood,gate,intake,transfer,fl,bl,fr,br,light,flowerRight");
        final OpModePhase[] phase = {OpModePhase.INIT};
        final int[] tick = {0};
        OpModeRunner.forTeamClass(ConfiguredV2TeleOp.CLASS, sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .keepBlackboard(true)
                .initLoopTicks(25)
                .activeTicks(400)
                .gamepads((p, t, g1, g2) -> {
                    phase[0] = p;
                    tick[0] = t;
                    boolean on = p == OpModePhase.ACTIVE;
                    g1.left_stick_y = on && t >= 10 && t < 80 ? -0.6f : 0f;
                    g1.left_stick_x = on && t >= 10 && t < 80 ? 0.3f : on && t >= 330 && t < 380 ? -0.5f : 0f;
                    g1.right_stick_x = on && t >= 40 && t < 70 ? 0.2f : 0f;
                    g1.y = on && t >= 120 && t < 123;
                    g1.right_trigger = on && t >= 200 && t < 260 ? 1f : 0f;
                    g1.b = on && t >= 300 && t < 303;
                })
                .eachTick(dt -> {
                    sim.step(dt);
                    if (phase[0] != OpModePhase.ACTIVE) return;
                    out.add(String.format(Locale.ROOT, "%d,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f", tick[0],
                            sim.shooter.getPower(), sim.shooter2.getPower(), sim.turretServo.getPosition(), sim.hood.getPosition(),
                            sim.gate.getPosition(), sim.intake.getPower(), sim.transfer.getPower(), sim.driveMotors[0].getPower(),
                            sim.driveMotors[1].getPower(), sim.driveMotors[2].getPower(), sim.driveMotors[3].getPower(),
                            sim.light.getPosition(), sim.flowerRight.getPosition()));
                })
                .run();
        return out;
    }

    @Test
    void offIsTheBaseCommitExactly() throws IOException {
        List<String> now = trace(bb -> bb.put(ConfiguredV2TeleOp.SHOT_MAP_TEXT, ShotMapTest.SAMPLE));
        if ("true".equals(System.getenv("SIM_WRITE_TRACE"))) {
            Files.createDirectories(TRACE.getParent());
            Files.write(TRACE, now, StandardCharsets.UTF_8);
        }
        List<String> base = Files.readAllLines(TRACE, StandardCharsets.UTF_8);
        assertEquals(base.size(), now.size(), "loops");
        for (int i = 0; i < base.size(); i++) assertEquals(base.get(i), now.get(i), "line " + i);
        assertTrue(now.stream().skip(1).anyMatch(l -> !l.split(",")[1].startsWith("0.000")), "the shooter ran: the trace is not empty");
    }

    /** The proof that the test above can fail: switched on with a map, the same run is different. */
    @Test
    void onWithAMapTheRunChanges() throws IOException {
        List<String> on = trace(bb -> {
            bb.put(ConfiguredV2TeleOp.SHOT_MAP, true);
            bb.put(ConfiguredV2TeleOp.SHOT_MAP_TEXT, ShotMapTest.SAMPLE);
        });
        List<String> base = Files.readAllLines(TRACE, StandardCharsets.UTF_8);
        assertTrue(!on.equals(base), "the map's speed and aim point must show");
    }

    /** On, with a broken file (or none: the sim has no app to read assets from), it is today's table: the base run. */
    @Test
    void onWithABrokenMapIsTodaysTable() throws IOException {
        List<String> base = Files.readAllLines(TRACE, StandardCharsets.UTF_8);
        List<String> broken = trace(bb -> {
            bb.put(ConfiguredV2TeleOp.SHOT_MAP, true);
            bb.put(ConfiguredV2TeleOp.SHOT_MAP_TEXT, ShotMapTest.SAMPLE.replaceFirst("3600", "NaN"));
        });
        assertEquals(base, broken, "a broken file");
        List<String> none = trace(bb -> bb.put(ConfiguredV2TeleOp.SHOT_MAP, true));
        assertEquals(base, none, "no file");
    }
}
