package org.firstinspires.ftc.teamcode.sim;

import static org.firstinspires.ftc.teamcode.sim.V2TeleOpSimTest.doubleTap;
import static org.firstinspires.ftc.teamcode.sim.V2TeleOpSimTest.telemetrySaid;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.loop.RunResult;
import org.horizon36596.simloop.opmode.GamepadScript;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.List;
import java.util.function.IntConsumer;

/**
 * The Camera TeleOp in SimLoop, with a 10 Hz camera whose frames arrive 0.1 s late and a little noise.
 * RED, in front of its south cell (up at kickoff). Judged, from the saved log, on where the turret
 * REALLY points (Test/aimErrorDeg), which the robot's code cannot see.
 */
class CameraTeleOpSimTest {

    private static final double X = -40.0, Y = -58.0;
    private static final GamepadScript HANDS_OFF = (phase, tick, g1, g2) -> { };

    private BioHorsV2Sim sim;
    private HiveCameraSim camera;
    private double[] aimError;
    private double startX = X, startY = Y;

    @BeforeEach
    void freshRobot() {
        OpMode.blackboard.clear();
        sim = new BioHorsV2Sim();
        camera = new HiveCameraSim(sim, 0.02);
        camera.noiseDeg = 0.5;          // PLACEHOLDER: the C270's real noise is not measured
        camera.noiseFraction = 0.005;
        OpMode.blackboard.put(ConfiguredV2TeleOp.CAMERA_AIM, true);
        OpMode.blackboard.put(ConfiguredV2TeleOp.HIVE_CAMERA, camera);
    }

    @AfterEach
    void clearBlackboard() {
        OpMode.blackboard.clear();
    }

    /** How far left of RED's south cell the turret really points, degrees. */
    private double aimErrorDeg() {
        double toCell = Math.atan2(-15.264 - camera.pivotY(), -12.75 - camera.pivotX());   // the cell's middle (SPEC -9.264), 6 in toward its opening
        return Math.toDegrees(Math.IEEEremainder(camera.turretDirRad() - toCell, 2 * Math.PI));
    }

    /** The robot really at (startX, startY, headingDeg), told {believed} by the auto, or nothing (null). */
    private RunResult run(String name, double headingDeg, double[] believed, int ticks, GamepadScript pads,
                          IntConsumer world) throws IOException {
        V2TeleOpSimTest.startAt(sim, startX, startY, Math.toRadians(headingDeg));
        if (believed == null) OpMode.blackboard.remove("biohors.pose");
        else OpMode.blackboard.put("biohors.pose", believed);
        Path dir = Paths.get("build", "sim", "robot-log").toAbsolutePath();
        Files.createDirectories(dir);
        Path file = dir.resolve(name + ".rlog");
        Files.deleteIfExists(file);
        OpMode.blackboard.put(ConfiguredV2TeleOp.LOG_DIR, dir.toString());
        OpMode.blackboard.put(ConfiguredV2TeleOp.LOG_FILE, name + ".rlog");
        aimError = new double[ticks];
        V2TeleOpSimTest.run(sim, ticks, pads, tick -> {
            if (world != null) world.accept(tick);
            camera.tick();
            aimError[tick] = aimErrorDeg();
        });
        return RunResult.fromRlog(name, file, ticks);
    }

    private double worst(int from, int to) {
        double w = 0.0;
        for (int i = from; i < to; i++) w = Math.max(w, Math.abs(aimError[i]));
        return w;
    }

    private static boolean readyBetween(RunResult log, int from, int to) {
        for (int i = from; i < to; i++) if ("true".equals(log.frames().get(i).get("RealOutputs/Shot/ready"))) return true;
        return false;
    }

    private static void fire(OpModePhase p, int t, com.qualcomm.robotcore.hardware.Gamepad g1, int at) {
        if (p == OpModePhase.ACTIVE) g1.y = t >= at && t < at + 3;
    }

    /** No auto, no hold-X, the robot set down somewhere and turned: it finds the hive and gets READY. */
    @Test
    void withNothingLocalizedItFindsTheHiveAndAimsAtIt() throws IOException {
        for (double heading : new double[] {0.0, 90.0, 130.0, 20.0}) {
            freshRobot();
            RunResult log = run("camera-search", heading, null, 600, (p, t, g1, g2) -> fire(p, t, g1, 540), null);
            assertEquals(0.0, worst(400, 600), 2.0, "heading " + heading + ": on the cell");
            assertEquals(X, log.metric("RealOutputs/Drive/xIn").get(590), 2.0, "heading " + heading + ": x");
            assertEquals(Y, log.metric("RealOutputs/Drive/yIn").get(590), 2.0, "heading " + heading + ": y");
            assertTrue(telemetrySaid("LOOKING FOR THE HIVE"), "the screen says it is searching");
            assertTrue(readyBetween(log, 540, 600), "heading " + heading + ": and it can shoot");
        }
    }

    /** The heading believed is 25 deg wrong, past what the Comp TeleOp's trim may correct. */
    @Test
    void aWrongHeadingIsCorrected() throws IOException {
        run("camera-heading", 60.0, new double[] {X, Y, Math.toRadians(75.0)}, 500, HANDS_OFF, null);
        assertTrue(Math.abs(aimError[20]) > 12.0, "it starts out wide: " + aimError[20]);
        assertEquals(0.0, worst(300, 500), 2.0, "then on the cell");
    }

    /** The Pinpoint dies and the robot is turned and driven: the turret stays on the cell by the camera. */
    @Test
    void withThePinpointDeadTheTurretFollowsTheCellByCameraAlone() throws IOException {
        RunResult log = run("camera-no-pinpoint", 60.0, new double[] {X, Y, Math.toRadians(60.0)}, 700, (p, t, g1, g2) -> {
            if (p != OpModePhase.ACTIVE) return;
            g1.right_stick_x = t >= 200 && t < 300 ? 0.25f : 0f;
            fire(p, t, g1, 600);
        }, tick -> {
            if (tick == 100) sim.pinpoint.forceFault(GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED);
        });
        double turned = Math.toDegrees(Math.abs(sim.drivePlant.getHeading()) - Math.toRadians(60.0));
        assertTrue(Math.abs(turned) > 15.0, "the robot really turned: " + turned);
        assertEquals(0.0, worst(400, 700), 2.0, "on the cell again");
        assertTrue(readyBetween(log, 600, 700), "and it can shoot");
    }

    /** With the camera covered from the start it never sees a hive: it keeps sweeping, inside its limits. */
    @Test
    void theSweepStaysInItsLimitsAndIsNeverReady() throws IOException {
        camera.blind = true;
        RunResult log = run("camera-blind", 0.0, null, 600, (p, t, g1, g2) -> fire(p, t, g1, 300), null);
        assertEquals("true", log.frames().get(500).get("RealOutputs/Vision/searching"), "still searching");
        assertFalse(readyBetween(log, 0, 600), "never READY without knowing where the hive is");
        List<Double> command = log.metric("RealOutputs/Turret/commandDeg");
        double min = 0.0, max = 0.0;
        for (double d : command) {
            min = Math.min(min, d);
            max = Math.max(max, d);
        }
        assertEquals(V2Constants.HIVE_SEARCH_MAX_DEG, max, 1e-6, "sweeps to the left limit and no further");
        assertEquals(-V2Constants.HIVE_SEARCH_MAX_DEG, min, 1e-6, "and the right one");
    }

    /** B, or the touchpad: a pose a little wrong is taken afresh from the tags, sweeping to find them first. */
    @Test
    void bAndTheTouchpadLocalizeFromTheCamera() throws IOException {
        for (int button = 0; button < 4; button++) {   // gamepad1's B, gamepad2's B, the touchpad, nothing
            int which = button;
            boolean pressed = button < 3;
            freshRobot();
            // Told a pose so wrong that the tags are out of view: only a sweep can find them.
            RunResult log = run("camera-touchpad", 60.0, new double[] {X, Y, Math.toRadians(150.0)}, 600, (p, t, g1, g2) -> {
                if (p != OpModePhase.ACTIVE) return;
                boolean down = t >= 100 && t < 105;
                g1.b = down && which == 0;
                g2.b = down && which == 1;
                g2.touchpad = down && which == 2;
            }, null);
            assertTrue(worst(60, 100) > 30.0, "it starts out aimed well wide");
            assertEquals(pressed, worst(450, 600) < 2.0, "button " + button + ": aim off by " + worst(450, 600));
            if (!pressed) continue;
            assertEquals(X, log.finalValue("RealOutputs/Drive/xIn"), 2.0, "x");
            assertEquals(Y, log.finalValue("RealOutputs/Drive/yIn"), 2.0, "y");
        }
    }

    /** Even with B's gate toggle switched on in Panels, B is only the camera's here. */
    @Test
    void bNeverMovesTheGateInTheCameraTeleOp() throws IOException {
        OpMode.blackboard.put(ConfiguredV2TeleOp.GATE_ON_B, true);
        double[] gate = new double[200];
        run("camera-b-gate", 60.0, new double[] {X, Y, Math.toRadians(60.0)}, 200, (p, t, g1, g2) -> {
            if (p == OpModePhase.ACTIVE) g1.b = t >= 50 && t < 55;
        }, tick -> gate[tick] = sim.gate.getPosition());
        for (int i = 0; i < 200; i++) assertEquals(V2Constants.GATE_CLOSED, gate[i], 0.0, "shut, tick " + i);
    }

    /** No hive in view: it sweeps, and a second press goes back to the pose and the aim it had. */
    @Test
    void aSecondPressCancelsTheSearch() throws IOException {
        camera.blind = true;
        RunResult log = run("camera-touchpad-cancel", 60.0, new double[] {X, Y, Math.toRadians(60.0)}, 500, (p, t, g1, g2) -> {
            if (p == OpModePhase.ACTIVE) g1.b = t >= 100 && t < 105 || t >= 250 && t < 255;
        }, null);
        assertTrue(worst(110, 250) > 20.0, "it swept");
        assertTrue(telemetrySaid("B to cancel"), "the screen says how to stop it");
        assertEquals("false", log.frames().get(300).get("RealOutputs/Vision/searching"), "stopped");
        assertEquals(0.0, worst(350, 500), 1.5, "back on the cell by the Pinpoint");
        assertEquals(X, log.finalValue("RealOutputs/Drive/xIn"), 0.1, "with the pose it had");
    }

    /** A slow loop near the limit: one big step must not go past it (the camera's cable). */
    @Test
    void aSlowLoopDoesNotStepPastTheSweepLimit() {
        org.firstinspires.ftc.teamcode.vision.HiveLocalizer lost = new org.firstinspires.ftc.teamcode.vision.HiveLocalizer(
                new org.firstinspires.ftc.teamcode.vision.HiveVision(), new com.pedropathing.math.Pose(0, 0, 0), false);
        double max = V2Constants.HIVE_SEARCH_MAX_DEG;
        assertEquals(max, lost.searchDeg(max - 1.0, 0.1), 1e-9);
        assertEquals(max - 6.0, lost.searchDeg(max, 0.1), 1e-9, "then it turns back");
    }

    /** Its north cell up, seen from the north; then the robot drives to the south side, where that hive
     *  cannot be shot at: no READY while the sighting is fresh, and the screen says where to go. */
    @Test
    void aCellSeenDownIsNotReady() throws IOException {
        for (boolean northUp : new boolean[] {true, false}) {
            freshRobot();
            camera.redTiltDeg = t -> northUp ? 30.0 : -30.0;
            startX = -40.0;
            startY = northUp ? 40.0 : -25.0;
            RunResult log = run("camera-cell-down", 0.0, new double[] {startX, startY, 0.0}, 350, (p, t, g1, g2) -> {
                if (p != OpModePhase.ACTIVE) return;
                g1.left_stick_x = t >= 150 && t < (northUp ? 210 : 165) ? 1f : 0f;   // strafes south
                fire(p, t, g1, 210);
            }, null);
            assertTrue(sim.drivePlant.getY() < -5.0, "it ends on the south side: " + sim.drivePlant.getY());
            assertEquals(northUp, telemetrySaid("THIS CELL IS DOWN: shoot from the NORTH side"), "north up " + northUp);
            assertEquals(!northUp, readyBetween(log, 225, 350), "READY, north up " + northUp);
        }
    }

    /** The turret meshed 6 deg off: learned with tags in view, then 38 in driven with the camera covered.
     *  The turret's offset must not bend the way the robot thinks it drove. */
    @Test
    void aTurretMeshedOffDoesNotBendTheDrive() throws IOException {
        camera.meshErrorDeg = 6.0;
        RunResult log = run("camera-mesh", 0.0, new double[] {X, Y, 0.0}, 600, (p, t, g1, g2) -> {
            if (p == OpModePhase.ACTIVE) g1.left_stick_x = t >= 300 && t < 340 ? -1f : 0f;   // strafes north
        }, tick -> camera.blind = tick < 100 || tick >= 290);
        assertEquals(6.0, aimError[95], 1.5, "it starts out wide");
        assertEquals(0.0, worst(250, 290), 1.5, "trimmed");
        double drove = sim.drivePlant.getY() - Y;
        assertTrue(drove > 25.0, "it really drove: " + drove);
        assertEquals(sim.drivePlant.getX(), log.finalValue("RealOutputs/Drive/xIn"), 1.0, "x after " + drove + " in");
        assertEquals(sim.drivePlant.getY(), log.finalValue("RealOutputs/Drive/yIn"), 1.0, "y");
        assertEquals(0.0, worst(500, 600), 2.0, "still on the cell");
    }

    /** MANUAL drives by the raw Pinpoint: a jump the camera put right for itself is still a fault there. */
    @Test
    void afterAJumpManualDoesNotAimTheChassisByTheWrongPose() throws IOException {
        run("camera-jump-manual", 60.0, new double[] {X, Y, Math.toRadians(60.0)}, 600, (p, t, g1, g2) -> {
            if (p != OpModePhase.ACTIVE) return;
            g1.x = doubleTap(t, 350);
            g1.left_trigger = t >= 400 ? 1f : 0f;
        }, tick -> {
            if (tick == 200) sim.pinpoint.setPosition(new org.firstinspires.ftc.robotcore.external.navigation.Pose2D(
                    org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH, X + 25.0, Y - 5.0,
                    org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.RADIANS, Math.toRadians(60.0)));
        });
        assertEquals(60.0, Math.toDegrees(sim.drivePlant.getHeading()), 1.0, "the chassis did not turn");
        assertTrue(telemetrySaid("auto-aim off: bad pose"), "the screen says why");
    }

    /** Driving and turning with everything healthy: the camera must not make a good aim worse. */
    @Test
    void whileDrivingTheCameraDoesNotUpsetAGoodAim() throws IOException {
        double[] worst = new double[2];
        for (int k = 0; k < 2; k++) {
            freshRobot();
            camera.blind = k == 0;
            run("camera-driving", 60.0, new double[] {X, Y, Math.toRadians(60.0)}, 600, (p, t, g1, g2) -> {
                if (p != OpModePhase.ACTIVE) return;
                double s = t < 100 || t > 500 ? 0.0 : (t - 100) * 0.02;   // hands off before and after
                g1.left_stick_x = (float) (0.4 * Math.sin(2.0 * s));
                g1.right_stick_x = (float) (0.25 * Math.sin(1.3 * s));
            }, null);
            worst[k] = worst(100, 600);
        }
        System.out.println("DRIVING worst aim error, camera covered / on: " + worst[0] + " / " + worst[1]);
        assertEquals(0.0, worst(550, 600), 1.5, "on the cell when it stops");
        assertTrue(worst[1] < worst[0] + 2.0, "covered " + worst[0] + ", on " + worst[1]);
    }

    /** The Pinpoint comes back counting from somewhere else, camera covered: the aim carries on. */
    @Test
    void aPinpointThatRestartsElsewhereDoesNotSwingTheTurret() throws IOException {
        run("camera-revival", 60.0, new double[] {X, Y, Math.toRadians(60.0)}, 500, HANDS_OFF, tick -> {
            if (tick == 150) sim.pinpoint.forceFault(GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED);
            if (tick == 200) {
                camera.blind = true;
                sim.pinpoint.setPosition(new org.firstinspires.ftc.robotcore.external.navigation.Pose2D(
                        org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH, 0.0, 0.0,
                        org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.RADIANS, 0.0));
                sim.pinpoint.clearFault();
            }
        });
        assertEquals(0.0, worst(350, 500), 2.0, "still on the cell");
    }

    /** A pose jump (the Pinpoint READY but wrong) is put right by the camera, with no hold-X. */
    @Test
    void aPoseJumpIsPutRightWithoutTheDriver() throws IOException {
        RunResult log = run("camera-jump", 60.0, new double[] {X, Y, Math.toRadians(60.0)}, 600, (p, t, g1, g2) -> fire(p, t, g1, 520),
                tick -> {
            camera.blind = tick >= 400;   // so that at the end only the cleared fault can make it READY
            if (tick == 200) sim.pinpoint.setPosition(new org.firstinspires.ftc.robotcore.external.navigation.Pose2D(
                    org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH, X + 12.0, Y - 5.0,
                    org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.RADIANS, Math.toRadians(60.0)));
        });
        assertTrue(worst(200, 260) > 5.0, "the jump did move the aim: " + worst(200, 260));
        assertEquals(0.0, worst(450, 600), 2.0, "back on the cell");
        assertTrue(readyBetween(log, 520, 600), "READY again");
        assertEquals("true", log.frames().get(599).get("RealOutputs/Drive/poseOk"), "the fault is cleared");
    }

    @Test
    void manualIsLockedForwardAndUsesNoCamera() throws IOException {
        RunResult log = run("camera-manual", 60.0, new double[] {X - 4.0, Y + 3.0, Math.toRadians(60.0)}, 400,
                (p, t, g1, g2) -> { if (p == OpModePhase.ACTIVE) g1.x = doubleTap(t, 250); }, null);
        assertEquals(X, log.metric("RealOutputs/Drive/xIn").get(240), 1.5, "corrected before MANUAL");
        assertEquals(X - 4.0, log.finalValue("RealOutputs/Drive/xIn"), 0.01, "MANUAL uses the Pinpoint alone");
        assertEquals(0.0, log.finalValue("RealOutputs/Turret/commandDeg"), 1e-9, "locked forward");
    }

    /** The real class with no webcam in the config does what the Comp TeleOp does, loop for loop. */
    @Test
    void withNoWebcamItIsTheCompTeleOp() {
        double[][] turret = new double[2][200];
        String[] classes = {"org.firstinspires.ftc.teamcode.teleop.V2TeleOp", "org.firstinspires.ftc.teamcode.teleop.CameraTeleOp"};
        for (int k = 0; k < 2; k++) {
            OpMode.blackboard.clear();
            BioHorsV2Sim robot = new BioHorsV2Sim();
            V2TeleOpSimTest.startAt(robot, X, Y, 0.0);
            int row = k;
            int[] n = {0};
            OpModePhase[] phase = {OpModePhase.INIT};
            OpModeRunner.forTeamClass(classes[k], robot.hardwareMap)
                    .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                    .keepBlackboard(true).initLoopTicks(25).activeTicks(200)
                    .gamepads((p, t, g1, g2) -> {
                        phase[0] = p;
                        g1.right_stick_x = p == OpModePhase.ACTIVE && t > 50 && t < 100 ? 0.4f : 0f;
                    })
                    .eachTick(dt -> {
                        robot.step(dt);
                        if (phase[0] == OpModePhase.ACTIVE) turret[row][n[0]++] = robot.turretServo.getPosition();
                    }).run();
            assertEquals(200, n[0]);
        }
        assertTrue(Math.abs(turret[0][199] - turret[0][20]) > 0.01, "the turret moved, so there is something to compare");
        for (int i = 0; i < 200; i++) assertEquals(turret[0][i], turret[1][i], 0.0, "turret, tick " + i);
    }
}
