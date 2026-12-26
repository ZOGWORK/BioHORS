package org.firstinspires.ftc.teamcode.vision;

import org.firstinspires.ftc.teamcode.aim.AimController;
import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Locale;

/**
 * What the hive camera's sightings mean: which cell is up, where the robot really is, and how far
 * off the turret points. Pure maths: no hardware, and time is passed in, so the sim runs it as is.
 *
 * The camera rides the turret and looks the way it shoots, pitched up (V2Constants.HIVE_CAMERA_*).
 * Each sighting goes through the same steps:
 *   1. UP or DOWN. The tags' bottom edges point at the hive's pivot, so they hang DOWN on the cell
 *      that is up and stand UP on the cell that is down. This is FIRST's test (|roll| under 90 deg),
 *      levelled by the camera's pitch: a camera pitched up 45 deg, nearly under a cell that is down,
 *      gets the wrong answer from FIRST's (HiveVisionTest). With the camera level the two are the same.
 *   2. CHECKS. The hive rests at exactly 30 deg, one way or the other. With it there, the tags give
 *      the camera's own pitch, roll and height; they must match the mount. A hive still swinging,
 *      a bad solve or a wrong mount number fails, and nothing is changed.
 *   3. POSITION. The tags' angle gives the camera's place and direction on the field, and through
 *      the mount the robot's centre. The difference from the Pinpoint's pose WHEN THE FRAME WAS
 *      TAKEN is an x / y offset, kept here and added to the Pinpoint's pose; the Pinpoint itself is
 *      never written. Small differences are smoothed in; a big one must repeat before it is believed.
 *      The heading is left to the Pinpoint.
 *   4. TURRET TRIM. Commanded direction minus the real one. It is worked out whole from each
 *      sighting, never added up, so it cannot wind up; and the bumpers' nudge is part of the command,
 *      so it never fights the driver. Only while the turret is settled.
 *
 * Field frame as everywhere (inches, +X right, +Y away from the audience, heading CCW). Hive body
 * frame: the same axes at the pivot, before the tilt; the tilt turns about +X, + = north cell up.
 */
public final class HiveVision {

    /** The pivot axis above the tiles, inches. SPEC (manual TU14). */
    static final double PIVOT_HEIGHT_IN = 43.95;
    /** Pivot to a cell's front along the bar, inches. SPEC (manual TU14: the hive is 42.91 in long). */
    static final double CELL_FRONT_IN = 42.91 / 2.0;
    /** The cell floor (where the tags are) from the pivot, square to the bar, inches. APPROX: worked
     *  out from the opening's 53.5 in lip (-1.36) and FIRST's CAD of the down cell (-1.43). */
    static final double CELL_FLOOR_IN = -1.4;
    /** The cluster origin (the opening's centre) above the tags, inches. SPEC (the SDK's cluster). */
    static final double ORIGIN_ABOVE_TAGS_IN = 5.622;
    /** The hive rests this far over, either way. SPEC (manual). */
    static final double REST_TILT_RAD = Math.toRadians(30.0);

    /** Sightings taken closer together than this are one frame, seconds. SPEC: the C270 gives at most
     *  30 frames a second at this size, 0.033 s apart. */
    static final double SAME_FRAME_S = 0.005;

    /** The Pinpoint's pose and the turret at one moment. */
    static final class Moment {
        final double atS, x, y, heading, turretCommandDeg, turretEstimateDeg;

        Moment(double atS, double x, double y, double heading, double turretCommandDeg, double turretEstimateDeg) {
            this.atS = atS;
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.turretCommandDeg = turretCommandDeg;
            this.turretEstimateDeg = turretEstimateDeg;
        }
    }

    /** One sighting that passed every check: the turret's pivot on the field, inches, and the way the
     *  turret really faced, radians CCW, when the frame was taken. */
    static final class Fix {
        final double takenAtS, pivotX, pivotY, turretDirRad;

        Fix(double takenAtS, double pivotX, double pivotY, double turretDirRad) {
            this.takenAtS = takenAtS;
            this.pivotX = pivotX;
            this.pivotY = pivotY;
            this.turretDirRad = turretDirRad;
        }
    }

    /** The fixes from the last {@link #see} call. */
    private final List<Fix> freshFixes = new ArrayList<>();

    /** The last moments, oldest first. */
    private final ArrayDeque<Moment> history = new ArrayDeque<>();

    private double offsetX, offsetY, trimDeg;
    /** Frames in a row with a big difference that agree, their average, and the last one's time. */
    private int farFrames;
    private double farX, farY, farAtS;

    private final FieldTargets.Cell[] up = new FieldTargets.Cell[Alliance.values().length];
    private final double[] upSeenAtS = new double[Alliance.values().length];

    private int fixes;
    private String lastReject = "";
    private double seenPitchDeg = Double.NaN, seenRollDeg = Double.NaN, seenHeightIn = Double.NaN;

    /** Every loop with a usable pose, before {@link #see}: the Pinpoint's own pose (no offset) and
     *  the turret's command and estimated angle, degrees. */
    public void recordMotion(double nowS, double x, double y, double headingRad,
                             double turretCommandDeg, double turretEstimateDeg) {
        history.addLast(new Moment(nowS, x, y, headingRad, turretCommandDeg, turretEstimateDeg));
        double keepS = V2Constants.HIVE_MAX_AGE_S + V2Constants.HIVE_TURRET_SETTLE_S;
        // Keep one moment older than that, so a frame of the greatest age still has one on each side.
        while (history.size() > 2) {
            Iterator<Moment> it = history.iterator();
            it.next();
            if (it.next().atS >= nowS - keepS) break;
            history.removeFirst();
        }
    }

    /** The camera's new sightings. */
    public void see(List<HiveSighting> sightings, double nowS) {
        int before = fixes;
        freshFixes.clear();
        for (HiveSighting s : sightings) see(s, nowS);
        // Tags were seen and none passed: far frames are no longer in a row. An empty list is only a
        // loop with no new frame, or no tags in view; takeOffset's gap limit covers that.
        if (!sightings.isEmpty() && fixes == before) farFrames = 0;
    }

    private void see(HiveSighting s, double nowS) {
        if (!s.isFinite()) {
            lastReject = "not a number";
            return;
        }
        if (s.tagsSeen < V2Constants.HIVE_MIN_TAGS) {   // one flat tag can solve two ways
            lastReject = "only " + s.tagsSeen + " tag";
            return;
        }
        if (s.ageS < 0.0 || s.ageS > V2Constants.HIVE_MAX_AGE_S) {
            lastReject = String.format(Locale.ROOT, "%.2f s old", s.ageS);
            return;
        }
        double mountPitch = Math.toRadians(V2Constants.HIVE_CAMERA_PITCH_UP_DEG);
        double cosP = Math.cos(mountPitch), sinP = Math.sin(mountPitch);

        // ----- 1. Up or down: how much the tags' bottom edge points at the floor -----
        boolean cellUp = s.r(1, 1) * cosP - s.r(2, 1) * sinP > 0.0;
        FieldTargets.Cell upCell = cellUp ? s.cell : s.cell.other();

        // ----- The cluster on the field with the hive at rest that way -----
        double tilt = upCell == FieldTargets.Cell.NORTH ? REST_TILT_RAD : -REST_TILT_RAD;
        double c = Math.cos(tilt), sn = Math.sin(tilt);
        double side = s.cell == FieldTargets.Cell.NORTH ? 1.0 : -1.0;   // the cell's end of the bar
        double along = side * CELL_FRONT_IN, above = CELL_FLOOR_IN + ORIGIN_ABOVE_TAGS_IN;
        double originX = FieldTargets.hiveX(s.alliance);
        double originY = along * c - above * sn;
        double originZ = PIVOT_HEIGHT_IN + along * sn + above * c;
        // The cluster's axes: x and y point back along -side in the hive's body, z up; then the tilt.
        double[][] axes = {
                {-side, 0.0, 0.0},
                {0.0, -side * c, -sn},
                {0.0, -side * sn, c}};
        // The camera's axes on the field, from the tags alone: [field axis][camera axis].
        double[][] cam = new double[3][3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                for (int k = 0; k < 3; k++) cam[i][j] += axes[i][k] * s.r(j, k);
            }
        }
        double camX = originX - (cam[0][0] * s.xIn + cam[0][1] * s.yIn + cam[0][2] * s.zIn);
        double camY = originY - (cam[1][0] * s.xIn + cam[1][1] * s.yIn + cam[1][2] * s.zIn);
        double camZ = originZ - (cam[2][0] * s.xIn + cam[2][1] * s.yIn + cam[2][2] * s.zIn);

        // ----- 2. Does the camera come out where it is really mounted? -----
        seenPitchDeg = asinDeg(cam[2][2]);
        seenRollDeg = asinDeg(cam[2][0]);
        seenHeightIn = camZ;
        if (Math.abs(seenPitchDeg - V2Constants.HIVE_CAMERA_PITCH_UP_DEG) > V2Constants.HIVE_ANGLE_TOLERANCE_DEG
                || Math.abs(seenRollDeg) > V2Constants.HIVE_ANGLE_TOLERANCE_DEG) {
            lastReject = String.format(Locale.ROOT, "swinging, or the mount: pitch %.0f, roll %.0f", seenPitchDeg, seenRollDeg);
            return;
        }
        if (Math.abs(camZ - V2Constants.HIVE_CAMERA_UP_IN) > V2Constants.HIVE_HEIGHT_TOLERANCE_IN) {
            lastReject = String.format(Locale.ROOT, "height %.1f in", camZ);
            return;
        }
        up[s.alliance.ordinal()] = upCell;
        upSeenAtS[s.alliance.ordinal()] = nowS - s.ageS;

        // ----- 3. The robot's place when the frame was taken, against the Pinpoint's -----
        Moment then = at(nowS - s.ageS);
        if (then == null) {
            lastReject = "no pose for that moment";
            return;
        }
        double turretDir = Math.atan2(cam[1][2], cam[0][2]) - Math.toRadians(V2Constants.HIVE_CAMERA_YAW_DEG);
        double fwd = V2Constants.HIVE_CAMERA_FORWARD_IN, left = V2Constants.HIVE_CAMERA_LEFT_IN;
        double pivotX = camX - (fwd * Math.cos(turretDir) - left * Math.sin(turretDir));
        double pivotY = camY - (fwd * Math.sin(turretDir) + left * Math.cos(turretDir));
        freshFixes.add(new Fix(then.atS, pivotX, pivotY, turretDir));
        double cosH = Math.cos(then.heading), sinH = Math.sin(then.heading);
        double pivotFromCentreX = cosH * V2Constants.TURRET_X_OFFSET_IN - sinH * V2Constants.TURRET_Y_OFFSET_IN;
        double pivotFromCentreY = sinH * V2Constants.TURRET_X_OFFSET_IN + cosH * V2Constants.TURRET_Y_OFFSET_IN;
        double newX = pivotX - pivotFromCentreX - then.x;
        double newY = pivotY - pivotFromCentreY - then.y;
        fixes++;
        lastReject = "";
        takeOffset(newX, newY, then.atS);

        // ----- 4. The turret: where it was told to point, less where it really pointed -----
        if (Math.hypot(newX - offsetX, newY - offsetY) > V2Constants.HIVE_TRIM_MAX_POSITION_ERROR_IN
                || !turretSettled(then)) return;
        double toOrigin = Math.atan2(originY - (then.y + offsetY + pivotFromCentreY),
                originX - (then.x + offsetX + pivotFromCentreX));
        // The origin in the turret's frame, through the mount.
        double yaw = Math.toRadians(V2Constants.HIVE_CAMERA_YAW_DEG);
        double out = s.zIn * cosP + s.yIn * sinP;
        double toLeft = -s.xIn;
        double seenAt = Math.atan2(left + out * Math.sin(yaw) + toLeft * Math.cos(yaw),
                fwd + out * Math.cos(yaw) - toLeft * Math.sin(yaw));
        double commanded = then.heading + Math.toRadians(then.turretCommandDeg);
        double newTrim = Math.toDegrees(AimController.wrap(commanded - (toOrigin - seenAt)));
        double max = V2Constants.HIVE_TRIM_MAX_DEG;
        trimDeg = Math.max(-max, Math.min(max, trimDeg + V2Constants.HIVE_FILTER_ALPHA * (newTrim - trimDeg)));
    }

    /** Smooths a near offset in; a far one replaces the offset once enough frames in a row agree. One
     *  frame can show several cells, all with the same mistake in them, so it counts once. */
    private void takeOffset(double x, double y, double takenAtS) {
        if (Math.hypot(x - offsetX, y - offsetY) <= V2Constants.HIVE_SNAP_IN) {
            offsetX += V2Constants.HIVE_FILTER_ALPHA * (x - offsetX);
            offsetY += V2Constants.HIVE_FILTER_ALPHA * (y - offsetY);
            farFrames = 0;
            return;
        }
        if (farFrames > 0 && takenAtS - farAtS < SAME_FRAME_S) return;
        if (takenAtS - farAtS > V2Constants.HIVE_SNAP_MAX_GAP_S) farFrames = 0;
        farAtS = takenAtS;
        if (farFrames == 0 || Math.hypot(x - farX, y - farY) > V2Constants.HIVE_SNAP_AGREE_IN) {
            farFrames = 1;
            farX = x;
            farY = y;
        } else {
            farFrames++;
            farX += (x - farX) / farFrames;
            farY += (y - farY) / farFrames;
        }
        if (farFrames >= V2Constants.HIVE_SNAP_FRAMES) {
            offsetX = farX;
            offsetY = farY;
            farFrames = 0;
        }
    }

    /** The turret had held still, by its command and its estimate, long enough to be there. */
    boolean turretSettled(Moment then) {
        double tolerance = V2Constants.HIVE_TURRET_SETTLE_DEG;
        if (Math.abs(then.turretCommandDeg - then.turretEstimateDeg) > tolerance) return false;
        double fromS = then.atS - V2Constants.HIVE_TURRET_SETTLE_S;
        if (history.isEmpty() || history.peekFirst().atS > fromS) return false;   // not watched that long
        for (Moment m : history) {
            if (m.atS >= fromS && m.atS <= then.atS
                    && Math.abs(m.turretCommandDeg - then.turretCommandDeg) > tolerance) return false;
        }
        return true;
    }

    /** The pose and turret at a past time, between the two loops around it; null if not kept. */
    Moment at(double atS) {
        Moment before = null;
        for (Moment m : history) {
            if (m.atS >= atS) {
                if (m.atS == atS) return m;
                if (before == null) return null;
                double f = (atS - before.atS) / (m.atS - before.atS);
                return new Moment(atS, before.x + f * (m.x - before.x), before.y + f * (m.y - before.y),
                        before.heading + f * AimController.wrap(m.heading - before.heading),
                        before.turretCommandDeg + f * (m.turretCommandDeg - before.turretCommandDeg),
                        before.turretEstimateDeg + f * (m.turretEstimateDeg - before.turretEstimateDeg));
            }
            before = m;
        }
        return null;
    }

    /** The driver put the pose right (hold X): drop the corrections, and any frame from before it.
     *  Which cell is up is still true. */
    public void reset() {
        history.clear();
        offsetX = 0.0;
        offsetY = 0.0;
        trimDeg = 0.0;
        farFrames = 0;
    }

    List<Fix> freshFixes() { return freshFixes; }

    /** Which way a sighting's tags are from the turret, degrees left of where it faced. */
    static double bearingDeg(HiveSighting s) {
        double pitch = Math.toRadians(V2Constants.HIVE_CAMERA_PITCH_UP_DEG);
        return Math.toDegrees(Math.atan2(-s.xIn, s.zIn * Math.cos(pitch) + s.yIn * Math.sin(pitch)))
                + V2Constants.HIVE_CAMERA_YAW_DEG;
    }

    /** Add to the Pinpoint's x, inches. */
    public double offsetXIn() { return offsetX; }

    /** Add to the Pinpoint's y, inches. */
    public double offsetYIn() { return offsetY; }

    /** Add to the turret's command, degrees, + = left. */
    public double trimDeg() { return trimDeg; }

    /** The cell of this alliance's hive last seen up; null if never seen. */
    public FieldTargets.Cell upCell(Alliance alliance) { return up[alliance.ordinal()]; }

    /** How long ago {@link #upCell} was seen, seconds; NaN if never. A hive can tip unseen. */
    public double upAgeS(Alliance alliance, double nowS) {
        return up[alliance.ordinal()] == null ? Double.NaN : nowS - upSeenAtS[alliance.ordinal()];
    }

    /** Sightings that passed every check. */
    public int fixes() { return fixes; }

    /** Why the last sighting was not used; "" if it was. */
    public String lastReject() { return lastReject; }

    // The mount as the last sighting shows it, for measuring the real one: with the robot still and
    // the hive at rest these are the camera's true pitch, roll and height.
    public double seenPitchDeg() { return seenPitchDeg; }

    public double seenRollDeg() { return seenRollDeg; }

    public double seenHeightIn() { return seenHeightIn; }

    private static double asinDeg(double v) {
        return Math.toDegrees(Math.asin(Math.max(-1.0, Math.min(1.0, v))));
    }
}
