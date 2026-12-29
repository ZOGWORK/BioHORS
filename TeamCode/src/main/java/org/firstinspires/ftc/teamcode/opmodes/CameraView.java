package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.camerastream.PanelsCameraStream;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.HiveCamera;
import org.firstinspires.ftc.teamcode.vision.HiveSighting;
import org.firstinspires.ftc.teamcode.vision.WebcamHiveCamera;

import java.util.List;
import java.util.Locale;

/**
 * See what the hive camera sees, live, in Panels (the team, 2026-12-28). Nothing on the robot moves:
 * no motor or servo is even looked up. For aiming the mount and checking the tags are read; not for
 * matches (the video uses the robot's Wi-Fi).
 *
 * Press INIT (PLAY is not needed), join the robot's Wi-Fi on a laptop, open Panels and add its Camera
 * Stream widget. The Driver Station lists the hive cells whose tags are being read. Leave the Driver
 * Station's own Camera Stream closed meanwhile: the camera hands each picture to one viewer only, so
 * the Panels video can freeze (INIT again).
 * NOT RUN ON A ROBOT YET.
 */
@TeleOp(name = "🐝 Camera View", group = "Setup")
public class CameraView extends LinearOpMode {

    /** Pictures a second sent to Panels. SET BY HAND: Panels' own default. */
    static final int VIDEO_FPS = 15;
    /** A cell stays on the screen this long after its last sighting, seconds. SET BY HAND. */
    static final double SEEN_HOLD_S = 0.5;

    @Override
    public void runOpMode() {
        HiveCamera camera = openCamera();
        boolean streaming = false;
        String seen = "";
        double seenAtS = 0.0;
        try {
            while (opModeInInit() || opModeIsActive()) {
                if (!streaming && camera.working()) {
                    startVideo(camera);
                    streaming = true;
                }
                double nowS = getRuntime();
                List<HiveSighting> fresh = camera.fresh();
                if (!fresh.isEmpty()) {
                    seen = describe(fresh);
                    seenAtS = nowS;
                }
                telemetry.addLine("CAMERA VIEW: nothing on the robot moves");
                telemetry.addData("Camera", camera.status());
                telemetry.addData("Video", streaming ? "Panels -> Camera Stream (http://192.168.43.1:8001)" : "waiting for the camera");
                telemetry.addData("Hive tags", !seen.isEmpty() && nowS - seenAtS <= SEEN_HOLD_S ? seen : "none in view");
                telemetry.update();
                sleep(50);
            }
        } finally {
            try {
                if (streaming) stopVideo();
            } finally {
                camera.close();   // whatever Panels does: left open, the next OpMode has no camera
            }
        }
    }

    /** e.g. "RED NORTH 4/4 tags, 52 in". The distance is from the lens to the cell's opening. */
    static String describe(List<HiveSighting> sightings) {
        StringBuilder out = new StringBuilder();
        for (HiveSighting s : sightings) {
            if (out.length() > 0) out.append("; ");
            out.append(String.format(Locale.ROOT, "%s %s %d/4 tags, %.0f in", s.alliance, s.cell, s.tagsSeen,
                    Math.sqrt(s.xIn * s.xIn + s.yIn * s.yIn + s.zIn * s.zIn)));
        }
        return out.toString();
    }

    // The sim swaps these three: it has no webcam and no Panels.
    protected HiveCamera openCamera() {
        return new WebcamHiveCamera(hardwareMap);
    }

    protected void startVideo(HiveCamera camera) {
        PanelsCameraStream.INSTANCE.startStream(((WebcamHiveCamera) camera).picture(), VIDEO_FPS);
    }

    protected void stopVideo() {
        PanelsCameraStream.INSTANCE.stopStream();
    }
}
