package org.firstinspires.ftc.teamcode.vision;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;

/**
 * One camera frame's view of one hive cell's four-tag cluster: where the cluster is and how it is
 * turned, in the camera's own frame. Any camera that can give this can be a {@link HiveCamera}.
 *
 * Camera frame (OpenCV): x right in the image, y down, z out of the lens; inches. The cluster's
 * origin is the centre of the cell's opening, and its axes are the SDK's: x to the reader's right,
 * y toward the tags' bottom edge, z into the tag.
 */
public final class HiveSighting {
    public final Alliance alliance;
    public final FieldTargets.Cell cell;
    /** How many of the cluster's four tags were read. */
    public final int tagsSeen;
    /** The cluster origin in the camera frame, inches. */
    public final double xIn, yIn, zIn;
    /** How long ago the frame was taken, seconds, when the sighting was handed over. An age and not
     *  a timestamp, so it means the same on the robot's clock and on the sim's. */
    public final double ageS;
    private final double[] rotation;

    /** @param rotation the cluster's axes in the camera frame, 3x3 row by row (nine numbers) */
    public HiveSighting(Alliance alliance, FieldTargets.Cell cell, int tagsSeen,
                        double xIn, double yIn, double zIn, double[] rotation, double ageS) {
        if (rotation.length != 9) throw new IllegalArgumentException("rotation needs 9 numbers, got " + rotation.length);
        this.alliance = alliance;
        this.cell = cell;
        this.tagsSeen = tagsSeen;
        this.xIn = xIn;
        this.yIn = yIn;
        this.zIn = zIn;
        this.rotation = rotation.clone();
        this.ageS = ageS;
    }

    /** Camera axis {@code row} (0 right, 1 down, 2 out) of cluster axis {@code col} (0 x, 1 y, 2 z). */
    public double r(int row, int col) {
        return rotation[3 * row + col];
    }

    boolean isFinite() {
        double sum = xIn + yIn + zIn + ageS;
        for (double v : rotation) sum += v;
        return !Double.isNaN(sum) && !Double.isInfinite(sum);
    }
}
