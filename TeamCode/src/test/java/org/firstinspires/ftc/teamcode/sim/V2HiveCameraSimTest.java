package org.firstinspires.ftc.teamcode.sim;

import static org.firstinspires.ftc.teamcode.sim.V2TeleOpSimTest.doubleTap;
import static org.firstinspires.ftc.teamcode.sim.V2TeleOpSimTest.telemetrySaid;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.loop.RunResult;
import org.horizon36596.simloop.opmode.GamepadScript;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.List;
import java.util.function.IntConsumer;

/**
 * The hive camera in the V2 teleop, run unchanged in SimLoop: RED, standing still in front of its south
 * cell (up at kickoff), with a 10 Hz camera whose frames arrive 0.1 s late. Judged on where the
 * turret REALLY points, not on what the code believes.
 */
class V2HiveCameraSimTest {

    private static final double X = -40.0, Y = -58.0;
    private static final GamepadScript HANDS_OFF = (phase, tick, g1, g2) -> { };

    private final BioHorsV2Sim sim = new BioHorsV2Sim();
    private final HiveCameraSim camera = new HiveCameraSim(sim, 0.02);

    @AfterEach
    void clearBlackboard() {
        OpMode.blackboard.clear();
    }

    /** {@link #aimErrorDeg()} at the last loop: the OpMode's end centres the turret. */
    private double lastAimErrorDeg;

    /** The robot really at (X, Y) heading 0, believing it is off by (dx, dy). */
    private List<V2TeleOpSimTest.Sample> run(double dx, double dy, int ticks, GamepadScript gamepads, IntConsumer before) {
        V2TeleOpSimTest.startAt(sim, X, Y, 0.0);
        OpMode.blackboard.put("biohors.pose", new double[] {X + dx, Y + dy, 0.0});
        return V2TeleOpSimTest.run(sim, ticks, gamepads, tick -> {
            if (before != null) before.accept(tick);
            camera.tick();
            lastAimErrorDeg = aimErrorDeg(camera);
        });
    }

    private void cameraOn() {
        OpMode.blackboard.put(ConfiguredV2TeleOp.HIVE_ENABLED, true);
        OpMode.blackboard.put(ConfiguredV2TeleOp.HIVE_CAMERA, camera);
    }

    /** How far left of RED's south cell the turret really points, degrees. */
    private static double aimErrorDeg(HiveCameraSim cam) {
        double toCell = Math.atan2(-15.264 - cam.pivotY(), -12.75 - cam.pivotX());   // the cell's middle (SPEC -9.264), 6 in toward its opening
        return Math.toDegrees(Math.IEEEremainder(cam.turretDirRad() - toCell, 2 * Math.PI));
    }

    private static Path logTo(String name) throws IOException {
        Path dir = Paths.get("build", "sim", "robot-log").toAbsolutePath();
        Files.createDirectories(dir);
        Path file = dir.resolve(name);
        Files.deleteIfExists(file);
        OpMode.blackboard.put(ConfiguredV2TeleOp.LOG_DIR, dir.toString());
        OpMode.blackboard.put(ConfiguredV2TeleOp.LOG_FILE, name);
        return file;
    }

    @Test
    void aPoseFiveInchesOffIsPutRight() throws IOException {
        cameraOn();
        camera.noiseDeg = 0.5;          // PLACEHOLDER: the C270's real noise is not measured
        camera.noiseFraction = 0.005;
        Path file = logTo("v2-hive-pose.rlog");
        run(-4.0, 3.0, 400, HANDS_OFF, null);
        RunResult log = RunResult.fromRlog("hive pose", file, 400);
        assertEquals(X, log.finalValue("RealOutputs/Drive/xIn"), 1.0, "the x it uses");
        assertEquals(Y, log.finalValue("RealOutputs/Drive/yIn"), 1.0, "the y it uses");
        assertEquals(0.0, lastAimErrorDeg, 1.0, "the turret really points at the cell");
        assertTrue(telemetrySaid("SOUTH up"), "the screen says which cell is up");
    }

    /** The same start without the camera, so the test above is known to need it. */
    @Test
    void withoutTheCameraThatPoseAimsWide() {
        run(-4.0, 3.0, 400, HANDS_OFF, null);
        assertTrue(Math.abs(lastAimErrorDeg) > 4.0, "off by " + lastAimErrorDeg);
    }

    @Test
    void aTurretMeshedSixDegreesOffIsTrimmedOntoTheCell() {
        for (double mesh : new double[] {6.0, -6.0}) {
            BioHorsV2Sim fresh = new BioHorsV2Sim();
            HiveCameraSim cam = new HiveCameraSim(fresh, 0.02);
            cam.meshErrorDeg = mesh;
            V2TeleOpSimTest.startAt(fresh, X, Y, 0.0);
            OpMode.blackboard.put(ConfiguredV2TeleOp.HIVE_ENABLED, true);
            OpMode.blackboard.put(ConfiguredV2TeleOp.HIVE_CAMERA, cam);
            double[] error = new double[500];
            V2TeleOpSimTest.run(fresh, 500, HANDS_OFF, tick -> {
                cam.tick();
                error[tick] = aimErrorDeg(cam);
            });
            // Once the turret has turned to the cell and before the camera trims it.
            assertTrue(java.util.stream.IntStream.range(28, 45).anyMatch(i -> Math.abs(error[i] - mesh) < 1.0), "it starts out wide");
            assertEquals(0.0, error[499], 0.5, "meshed " + mesh + " deg off");
        }
    }

    @Test
    void theBumpersNudgeStaysOnTopOfTheTrim() {
        cameraOn();
        camera.meshErrorDeg = 6.0;
        // Three RB presses (6 deg right) at 6 s, then 6 s more of camera frames that could undo them.
        run(0.0, 0.0, 600, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.right_bumper = tick >= 300 && tick < 330 && (tick - 300) % 10 < 3;
        }, null);
        assertEquals(-6.0, lastAimErrorDeg, 0.5, "6 deg right of the cell, as the driver asked");
    }

    @Test
    void holdXClearsTheCorrectionAndTheTrim() throws IOException {
        cameraOn();
        camera.meshErrorDeg = 6.0;
        Path file = logTo("v2-hive-reset.rlog");
        double[] turretBefore = new double[1];
        // Corrected for 6 s; then the camera is covered and X is held.
        run(-4.0, 3.0, 600, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.x = tick >= 320 && tick < 440;
        }, tick -> {
            if (tick == 300) {
                camera.blind = true;
                turretBefore[0] = aimErrorDeg(camera);
            }
        });
        assertEquals(0.0, turretBefore[0], 0.5, "corrected and trimmed before the reset");
        RunResult log = RunResult.fromRlog("hive reset", file, 600);
        assertEquals(0.0, log.finalValue("RealOutputs/Vision/offsetXIn"), 0.0);
        assertEquals(0.0, log.finalValue("RealOutputs/Vision/offsetYIn"), 0.0);
        assertEquals(0.0, log.finalValue("RealOutputs/Vision/trimDeg"), 0.0);
        // RED's reset spot, exactly: nothing of the old correction left on it.
        assertEquals(org.firstinspires.ftc.teamcode.teleop.MainHorsTeleOp.RESET_X_IN,
                log.finalValue("RealOutputs/Drive/xIn"), 0.01, "the pose is the reset spot's");
    }

    @Test
    void manualIsLockedForwardAndUsesNoCamera() throws IOException {
        cameraOn();
        camera.meshErrorDeg = 6.0;
        Path file = logTo("v2-hive-manual.rlog");
        List<V2TeleOpSimTest.Sample> s = run(-4.0, 3.0, 500, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.x = doubleTap(tick, 300);
        }, null);
        for (int i = 345; i < 500; i++) {
            assertEquals(V2Constants.TURRET_CENTRE_POS, s.get(i).turretServo(), 1e-9, "locked forward, tick " + i);
        }
        RunResult log = RunResult.fromRlog("hive manual", file, 500);
        assertEquals(X - 4.0, log.finalValue("RealOutputs/Drive/xIn"), 0.01, "MANUAL uses the Pinpoint alone");
        assertTrue(Math.abs(log.finalValue("RealOutputs/Vision/offsetXIn")) > 3.0, "though the camera had a correction");
    }

    /** The real WebcamHiveCamera with no webcam in the config. */
    @Test
    void aMissingWebcamIsSaidAndChangesNothing() {
        List<V2TeleOpSimTest.Sample> off = run(-4.0, 3.0, 200, HANDS_OFF, null);
        OpMode.blackboard.clear();
        BioHorsV2Sim second = new BioHorsV2Sim();
        V2TeleOpSimTest.startAt(second, X, Y, 0.0);
        OpMode.blackboard.put("biohors.pose", new double[] {X - 4.0, Y + 3.0, 0.0});
        OpMode.blackboard.put(ConfiguredV2TeleOp.HIVE_ENABLED, true);
        List<V2TeleOpSimTest.Sample> missing = V2TeleOpSimTest.run(second, 200, HANDS_OFF, null);
        assertTrue(telemetrySaid("Hive : camera MISSING"), "the screen says so");
        assertSameRun(off, missing);
    }

    @Test
    void withTheFlagOffTheCameraIsNeverAskedAndNothingChanges() {
        assertFalse(V2Constants.HIVE_CAMERA_ENABLED, "off until the camera is mounted");
        List<V2TeleOpSimTest.Sample> plain = run(-4.0, 3.0, 200, HANDS_OFF, null);
        OpMode.blackboard.clear();
        BioHorsV2Sim second = new BioHorsV2Sim();
        HiveCameraSim offered = new HiveCameraSim(second, 0.02);
        V2TeleOpSimTest.startAt(second, X, Y, 0.0);
        OpMode.blackboard.put("biohors.pose", new double[] {X - 4.0, Y + 3.0, 0.0});
        OpMode.blackboard.put(ConfiguredV2TeleOp.HIVE_CAMERA, offered);
        List<V2TeleOpSimTest.Sample> s = V2TeleOpSimTest.run(second, 200, HANDS_OFF, tick -> offered.tick());
        assertEquals(0, offered.asked, "never asked for a frame");
        assertFalse(telemetrySaid("Hive"), "no Hive line");
        assertSameRun(plain, s);
    }

    private static void assertSameRun(List<V2TeleOpSimTest.Sample> a, List<V2TeleOpSimTest.Sample> b) {
        assertEquals(a.size(), b.size());
        for (int i = 0; i < a.size(); i++) {
            assertEquals(a.get(i).turretServo(), b.get(i).turretServo(), 0.0, "turret, tick " + i);
            assertEquals(a.get(i).light(), b.get(i).light(), 0.0, "light, tick " + i);
            assertEquals(a.get(i).shooterRpm(), b.get(i).shooterRpm(), 0.0, "shooter, tick " + i);
        }
    }
}
