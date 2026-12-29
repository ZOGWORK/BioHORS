package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * The Logitech C270 on the turret, read with the SDK's own AprilTag processor (its default library
 * has the BIOBUZZ hive clusters, and it has a built-in C270 calibration at 640x480). The tag work
 * runs on the camera's own thread; {@link #fresh()} only picks up finished results.
 *
 * A camera that is missing, unplugged or fails to open is only a status line: see {@link #status()}.
 * The SDK's robotPose is not used: its BIOBUZZ clusters all sit at field position (0, 0, 0), so
 * {@link HiveVision} works the position out itself. NOT RUN ON A ROBOT YET.
 */
public final class WebcamHiveCamera implements HiveCamera {

    // SPEC: the resolution the SDK's C270 calibration was made at.
    private static final int WIDTH_PX = 640, HEIGHT_PX = 480;
    private static final int TAGS_PER_CLUSTER = 4;   // SPEC (manual TU14; the SDK's getBioBuzzCluster)

    private AprilTagProcessor tags;
    private VisionPortal portal;
    /** Why there is no camera, or null. */
    private String problem;

    public WebcamHiveCamera(HardwareMap hardwareMap) {
        try {
            WebcamName webcam = hardwareMap.get(WebcamName.class, V2Constants.HIVE_CAMERA_NAME);
            if (!webcam.isAttached()) {
                problem = "MISSING: unplugged (check its USB cable)";
                return;
            }
            tags = new AprilTagProcessor.Builder()
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .build();
            portal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(new Size(WIDTH_PX, HEIGHT_PX))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)   // less USB bandwidth than YUY2
                    .enableLiveView(false)
                    .addProcessor(tags)
                    .build();
        } catch (Exception | LinkageError e) {   // LinkageError: the vision native library
            problem = "MISSING: " + e.getMessage();
        }
    }

    @Override
    public List<HiveSighting> fresh() {
        if (problem != null) return Collections.emptyList();
        try {
            List<AprilTagDetection> detections = tags.getFreshDetections();   // null: no new frame
            if (detections == null || detections.isEmpty()) return Collections.emptyList();
            long nowNanos = System.nanoTime();   // one time for the frame: its sightings share an age
            List<HiveSighting> out = new ArrayList<>(detections.size());
            for (AprilTagDetection d : detections) {
                if (!(d instanceof AprilTagClusterDetection) || d.rawPose == null) continue;
                HiveSighting s = sighting((AprilTagClusterDetection) d, nowNanos);
                if (s != null) out.add(s);
            }
            return out;
        } catch (Exception e) {
            problem = "ERROR: " + e.getMessage();
            return Collections.emptyList();
        }
    }

    /** A hive cluster as a sighting; null for any other cluster. */
    static HiveSighting sighting(AprilTagClusterDetection d, long nowNanos) {
        Alliance alliance;
        FieldTargets.Cell cell;
        switch (d.metadata.name) {   // SPEC: the SDK's names; SCORING is the far (north) side
            case "RED SCORING": alliance = Alliance.RED; cell = FieldTargets.Cell.NORTH; break;
            case "RED AUDIENCE": alliance = Alliance.RED; cell = FieldTargets.Cell.SOUTH; break;
            case "BLUE SCORING": alliance = Alliance.BLUE; cell = FieldTargets.Cell.NORTH; break;
            case "BLUE AUDIENCE": alliance = Alliance.BLUE; cell = FieldTargets.Cell.SOUTH; break;
            default: return null;
        }
        double[] r = new double[9];
        for (int i = 0; i < 9; i++) r[i] = d.rawPose.R.get(i / 3, i % 3);
        return new HiveSighting(alliance, cell, Math.round(d.percentClusterFound * TAGS_PER_CLUSTER / 100f),
                d.rawPose.x, d.rawPose.y, d.rawPose.z, r, (nowNanos - d.frameAcquisitionNanoTime) * 1e-9);
    }

    /** The live picture, for a viewer (opmodes/CameraView); null with no camera. */
    public CameraStreamSource picture() {
        return portal;
    }

    @Override
    public boolean working() {
        return problem == null && portal.getCameraState() == VisionPortal.CameraState.STREAMING;
    }

    @Override
    public String status() {
        if (problem != null) return problem;
        VisionPortal.CameraState state = portal.getCameraState();
        switch (state) {
            case STREAMING: return String.format(Locale.ROOT, "live, %.0f fps", portal.getFps());
            case ERROR: return "ERROR: did not open (unplug it and plug it back in)";
            case OPENING_CAMERA_DEVICE:
            case CAMERA_DEVICE_READY:
            case STARTING_STREAM: return "starting";
            default: return state.name();
        }
    }

    /** On its own thread: the SDK's close waits for a camera that is still opening, and an OpMode
     *  that hangs while stopping restarts the robot app. */
    @Override
    public void close() {
        VisionPortal open = portal;
        if (open == null) return;
        if (problem == null) problem = "closed";
        Thread closer = new Thread(open::close, "BioHORS-hive-camera-close");
        closer.setDaemon(true);
        closer.start();
    }
}
