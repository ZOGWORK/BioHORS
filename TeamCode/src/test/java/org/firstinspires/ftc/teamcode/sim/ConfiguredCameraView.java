package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.opmodes.CameraView;
import org.firstinspires.ftc.teamcode.vision.HiveCamera;
import org.firstinspires.ftc.teamcode.vision.HiveSighting;

import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * The Camera View OpMode with a fake camera and no Panels. The fake is built here, as this class loader
 * has its own HiveCamera; the test says on the blackboard when it works and when it sees a cell.
 * Without {@link #WORKING} it opens the real WebcamHiveCamera.
 */
public class ConfiguredCameraView extends CameraView {

    static final String WORKING = "cameraView.working", SEES = "cameraView.sees";
    /** Present: stopping the video throws. */
    static final String STOP_FAILS = "cameraView.stopFails";
    /** A List of String: what the OpMode did, in order: "start", "stop", "close". */
    static final String EVENTS = "cameraView.events";

    @Override
    protected HiveCamera openCamera() {
        if (!blackboard.containsKey(WORKING)) return super.openCamera();
        return new HiveCamera() {
            @Override public List<HiveSighting> fresh() {
                if (!((BooleanSupplier) blackboard.get(SEES)).getAsBoolean()) return Collections.emptyList();
                return Collections.singletonList(new HiveSighting(Alliance.RED, FieldTargets.Cell.NORTH, 3,
                        0.0, 30.0, 40.0, new double[] {1, 0, 0, 0, 1, 0, 0, 0, 1}, 0.1));
            }
            @Override public boolean working() { return ((BooleanSupplier) blackboard.get(WORKING)).getAsBoolean(); }
            @Override public String status() { return working() ? "live, 30 fps" : "starting"; }
            @Override public void close() { event("close"); }
        };
    }

    @Override
    protected void startVideo(HiveCamera camera) {
        event("start");
    }

    @Override
    protected void stopVideo() {
        event("stop");
        if (blackboard.containsKey(STOP_FAILS)) throw new IllegalStateException("Panels is gone");
    }

    @SuppressWarnings("unchecked")
    private void event(String what) {
        ((List<String>) blackboard.get(EVENTS)).add(what);
    }
}
