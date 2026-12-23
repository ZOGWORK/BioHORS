package org.firstinspires.ftc.teamcode.vision;

import java.util.List;

/**
 * A camera that sees the hives' AprilTags. V2TeleOp only knows this, so the C270 webcam
 * ({@link WebcamHiveCamera}) can be swapped for another camera, and the sim can pass a fake.
 * Nothing here may throw: a broken camera must never stop the robot.
 */
public interface HiveCamera {
    /** The sightings from frames that arrived since the last call; empty when there is nothing new. */
    List<HiveSighting> fresh();

    /** True while frames are coming in. */
    boolean working();

    /** The camera's state in words for the Driver Station, e.g. "live, 18 fps" or "MISSING: ...". */
    String status();

    /** Lets go of the camera. Call once, when the OpMode ends. */
    void close();
}
