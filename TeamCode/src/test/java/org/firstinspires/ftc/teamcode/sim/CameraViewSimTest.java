package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.BooleanSupplier;

/** The Camera View OpMode on a fake camera: when it starts and stops the video, and what it says. The
 *  video itself (Panels, a real webcam) can only be checked on the robot. */
class CameraViewSimTest {

    private final List<String> events = new ArrayList<>();
    private final BioHorsV2Sim sim = new BioHorsV2Sim();
    private int tick;

    @AfterEach
    void clear() {
        OpMode.blackboard.clear();
    }

    private String run() {
        OpMode.blackboard.put(ConfiguredCameraView.EVENTS, events);
        double gate = sim.gate.getPosition(), turret = sim.turretServo.getPosition();
        OpModeRunResult result = OpModeRunner.forTeamClass("org.firstinspires.ftc.teamcode.sim.ConfiguredCameraView", sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .keepBlackboard(true)
                .initLoopTicks(60)
                .activeTicks(60)
                .eachTick(dt -> tick++)
                .run();
        assertEquals(gate, sim.gate.getPosition(), 0.0, "the gate is never driven");
        assertEquals(turret, sim.turretServo.getPosition(), 0.0, "nor the turret");
        StringBuilder all = new StringBuilder();
        for (List<String> screen : result.telemetry().transmissions()) all.append(String.join("\n", screen)).append("\n===\n");
        return all.toString();
    }

    @Test
    void theVideoStartsOnceTheCameraIsLiveInInitAndStopsBeforeTheCameraCloses() {
        OpMode.blackboard.put(ConfiguredCameraView.WORKING, (BooleanSupplier) () -> {
            boolean live = tick >= 20;
            if (live && events.isEmpty()) events.add("live");
            return live;
        });
        OpMode.blackboard.put(ConfiguredCameraView.SEES, (BooleanSupplier) () -> tick >= 30 && tick < 50);
        String said = run();
        assertEquals(Arrays.asList("live", "start", "stop", "close"), events, "each once, and in this order");
        assertTrue(said.indexOf("waiting for the camera") < said.indexOf("8001"), said);
        assertTrue(said.contains("RED NORTH 3/4 tags, 50 in"), said);
        String last = said.substring(said.lastIndexOf("CAMERA VIEW"));
        assertTrue(last.contains("none in view"), "a cell that left the picture leaves the screen: " + last);
    }

    /** Left open, the camera could not be opened by the next OpMode. */
    @Test
    void theCameraClosesEvenWhenStoppingTheVideoFails() {
        OpMode.blackboard.put(ConfiguredCameraView.WORKING, (BooleanSupplier) () -> true);
        OpMode.blackboard.put(ConfiguredCameraView.SEES, (BooleanSupplier) () -> false);
        OpMode.blackboard.put(ConfiguredCameraView.STOP_FAILS, true);
        assertThrows(RuntimeException.class, this::run);
        assertEquals(Arrays.asList("start", "stop", "close"), events);
    }

    /** The real WebcamHiveCamera with no webcam in the configuration. */
    @Test
    void withNoWebcamItSaysSoAndStartsNoVideo() {
        String said = run();
        assertTrue(said.contains("MISSING"), said);
        assertEquals(new ArrayList<String>(), events, "no video without a camera");
    }
}
