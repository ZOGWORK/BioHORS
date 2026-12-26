package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.aim.AimController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

import java.util.List;

/**
 * Where the robot is, for the Camera TeleOp: the Pinpoint's motion, put on the field by the hive
 * camera. Pure maths: no hardware, and time is passed in.
 *
 * HiveVision checks the sightings and gives where the turret's pivot was and which way the turret
 * faced; this turns that into the robot's pose and keeps one correction (a turn and a shift) from the
 * Pinpoint's pose to it. So, unlike HiveVision's own x / y offset, the heading is corrected too, and
 * the Pinpoint may start anywhere. The Pinpoint itself is never written.
 *
 * One sighting cannot tell a wrong heading from a turret meshed off its marks: both turn the camera. So
 * a small difference (within HIVE_SNAP_DEG) is taken as the turret's, {@link #trimDeg}, and leaves the
 * heading and the driving directions alone; a big one, or the first fix with nothing localized, is taken
 * as the heading's. In that last case a turret's own offset ends up in the heading: the aim is right while
 * tags are in view, and the position drifts by it (6 deg: 1 in every 10 in) until they are seen again.
 *
 *   - Pinpoint good: near differences are smoothed in, a far one must repeat (as HiveVision's). The
 *     heading is only taken while the turret is settled, as a moving turret's angle is a guess.
 *   - Pinpoint unusable: each sighting is taken as it is, and the pose holds still between them.
 *   - Not localized (no auto, no hold-X, nothing seen yet), or no Pinpoint and nothing seen for a
 *     while: {@link #searching}, and {@link #searchDeg} sweeps the turret for a hive.
 */
public final class HiveLocalizer {

    private final HiveVision hive;

    /** The Pinpoint's last usable pose; it stands still while the Pinpoint is unusable. */
    private double refX, refY, refH;
    private boolean pinpointAlive = true, haveRef;
    /** The correction: field = turned by turn, then shifted. */
    private double turn, shiftX, shiftY;
    /** The turret really points this far left of its command (gears meshed off), radians. */
    private double mesh;

    private boolean localized;
    /** The driver asked for a fresh fix ({@link #relocalize}) and it has not come yet. */
    private boolean relocalizing;
    private double lastFixS = Double.NEGATIVE_INFINITY, lastSeenS = Double.NEGATIVE_INFINITY;
    private double nowS;

    /** Frames in a row that disagree with the pose but agree with each other: the last one's correction. */
    private int farFrames;
    private double farTurn, farShiftX, farShiftY, farAtS = Double.NEGATIVE_INFINITY;

    private double lookDeg;
    private int sweep = 1;

    /** @param start the pose to begin from; @param localized it is a real one (the auto's), not a default */
    public HiveLocalizer(HiveVision hive, Pose start, boolean localized) {
        this.hive = hive;
        this.localized = localized;
        refX = start.x();
        refY = start.y();
        refH = start.heading();
    }

    /** Every loop, before {@link #see}. {@code pinpoint} is null while it is unusable. */
    public void update(double nowS, Pose pinpoint, double turretCommandDeg, double turretEstimateDeg) {
        this.nowS = nowS;
        if (pinpoint != null) {
            if (haveRef && !pinpointAlive) {
                // Back from a fault, perhaps counting from somewhere else: carry on from the pose we had.
                Pose held = pose();
                hive.reset();
                setRef(pinpoint);
                correctTo(held.x(), held.y(), held.heading(), refX, refY, refH);
                farFrames = 0;
            } else {
                setRef(pinpoint);
            }
            haveRef = true;
        }
        pinpointAlive = pinpoint != null;
        hive.recordMotion(nowS, refX, refY, refH, turretCommandDeg, turretEstimateDeg);
    }

    private void setRef(Pose p) {
        refX = p.x();
        refY = p.y();
        refH = p.heading();
    }

    /** After {@link HiveVision#see}, with the same sightings. */
    public void see(List<HiveSighting> sightings) {
        for (HiveSighting s : sightings) {
            HiveVision.Moment then = s.isFinite() ? hive.at(nowS - s.ageS) : null;
            if (then == null) continue;
            // Any tags, used or not: worth holding the turret on while it searches.
            lastSeenS = nowS;
            lookDeg = then.turretEstimateDeg + HiveVision.bearingDeg(s);
        }
        for (HiveVision.Fix fix : hive.freshFixes()) use(fix);
    }

    private void use(HiveVision.Fix fix) {
        HiveVision.Moment then = hive.at(fix.takenAtS);
        if (then == null) return;
        double predictedH = then.heading + turn;
        boolean settled = hive.turretSettled(then);
        boolean headingKnown = settled || !pinpointAlive;
        double h = !headingKnown ? predictedH : fix.turretDirRad - mesh
                - Math.toRadians(settled ? then.turretCommandDeg : then.turretEstimateDeg);
        double cos = Math.cos(h), sin = Math.sin(h);
        double x = fix.pivotX - (cos * V2Constants.TURRET_X_OFFSET_IN - sin * V2Constants.TURRET_Y_OFFSET_IN);
        double y = fix.pivotY - (sin * V2Constants.TURRET_X_OFFSET_IN + cos * V2Constants.TURRET_Y_OFFSET_IN);

        if (!pinpointAlive) {
            correctTo(x, y, h, then.x, then.y, then.heading);
            accept(fix);
            return;
        }
        double predictedX = shiftX + Math.cos(turn) * then.x - Math.sin(turn) * then.y;
        double predictedY = shiftY + Math.sin(turn) * then.x + Math.cos(turn) * then.y;
        double turnError = AimController.wrap(h - predictedH);
        if (localized && Math.hypot(x - predictedX, y - predictedY) <= V2Constants.HIVE_SNAP_IN
                && Math.abs(turnError) <= Math.toRadians(V2Constants.HIVE_SNAP_DEG)) {
            double a = V2Constants.HIVE_FILTER_ALPHA;
            correctTo(predictedX + a * (x - predictedX), predictedY + a * (y - predictedY), predictedH,
                    then.x, then.y, then.heading);
            double max = Math.toRadians(V2Constants.HIVE_TRIM_MAX_DEG);
            mesh = Math.max(-max, Math.min(max, mesh + a * turnError));
            farFrames = 0;
            accept(fix);
            return;
        }
        if (!localized && !headingKnown) return;   // the first fix must give the heading too
        // One frame can show several cells with the same mistake in them, so it counts once.
        if (farFrames > 0 && fix.takenAtS - farAtS < HiveVision.SAME_FRAME_S) return;
        double agreeX = farShiftX + Math.cos(farTurn) * then.x - Math.sin(farTurn) * then.y;
        double agreeY = farShiftY + Math.sin(farTurn) * then.x + Math.cos(farTurn) * then.y;
        boolean agrees = farFrames > 0 && fix.takenAtS - farAtS <= V2Constants.HIVE_SNAP_MAX_GAP_S
                && Math.hypot(x - agreeX, y - agreeY) <= V2Constants.HIVE_SNAP_AGREE_IN
                && Math.abs(AimController.wrap(h - then.heading - farTurn)) <= Math.toRadians(V2Constants.HIVE_SNAP_DEG);
        farFrames = agrees ? farFrames + 1 : 1;
        farAtS = fix.takenAtS;
        farTurn = AimController.wrap(h - then.heading);
        farShiftX = x - (Math.cos(farTurn) * then.x - Math.sin(farTurn) * then.y);
        farShiftY = y - (Math.sin(farTurn) * then.x + Math.cos(farTurn) * then.y);
        if (farFrames >= V2Constants.HIVE_SNAP_FRAMES) {
            turn = farTurn;
            shiftX = farShiftX;
            shiftY = farShiftY;
            farFrames = 0;
            accept(fix);
        }
    }

    /** Sets the correction that takes one Pinpoint pose to one field pose. */
    private void correctTo(double x, double y, double h, double fromX, double fromY, double fromH) {
        turn = AimController.wrap(h - fromH);
        shiftX = x - (Math.cos(turn) * fromX - Math.sin(turn) * fromY);
        shiftY = y - (Math.sin(turn) * fromX + Math.cos(turn) * fromY);
    }

    private void accept(HiveVision.Fix fix) {
        localized = true;
        relocalizing = false;
        lastFixS = Math.max(lastFixS, fix.takenAtS);
    }

    /** The driver put the robot in the reset corner (hold X): that is the pose, with no correction. */
    public void reset(Pose at) {
        hive.reset();
        setRef(at);
        haveRef = true;
        turn = 0.0;
        shiftX = 0.0;
        shiftY = 0.0;
        mesh = 0.0;
        farFrames = 0;
        lastFixS = Double.NEGATIVE_INFINITY;
        localized = true;
        relocalizing = false;
    }

    /** The driver's button: take the pose afresh from the camera, sweeping for a hive if none is in view.
     *  Pressed again before it is found: never mind, carry on with the pose as it was. */
    public void relocalize() {
        if (relocalizing) {
            relocalizing = false;
            localized = true;
        } else if (localized) {   // already looking, if not
            relocalizing = true;
            localized = false;
            lastFixS = Double.NEGATIVE_INFINITY;
            farFrames = 0;
        }
    }

    /** From {@link #relocalize} until the fix (or the second press). */
    public boolean relocalizing() { return relocalizing; }

    /** The robot on the field, inches and radians CCW. */
    public Pose pose() {
        return new Pose(shiftX + Math.cos(turn) * refX - Math.sin(turn) * refY,
                shiftY + Math.sin(turn) * refX + Math.cos(turn) * refY, AimController.wrap(refH + turn));
    }

    /** How far the Pinpoint's directions are turned to the field's, radians CCW (for its velocity). */
    public double turnRad() { return turn; }

    /** Add to the turret's command, degrees, + = left. */
    public double trimDeg() { return -Math.toDegrees(mesh); }

    /** A sighting was used a moment ago: the camera itself vouches for the pose. */
    public boolean tracking() { return nowS - lastFixS <= V2Constants.HIVE_TRACK_S; }

    /** The pose has come from the auto, a hold-X or a hive at least once. */
    public boolean localized() { return localized; }

    /** When the newest used frame was taken, seconds. */
    public double lastFixS() { return lastFixS; }

    /** Nothing says where the hive is: sweep for it. */
    public boolean searching() {
        return (!localized || !pinpointAlive) && nowS - lastFixS > V2Constants.HIVE_LOST_S;
    }

    /** The turret's next command while {@link #searching}: onto any tags just seen, else on with the sweep. */
    public double searchDeg(double commandDeg, double dt) {
        double max = V2Constants.HIVE_SEARCH_MAX_DEG;
        if (nowS - lastSeenS <= V2Constants.HIVE_LOST_S) return Math.max(-max, Math.min(max, lookDeg));
        if (commandDeg >= max) sweep = -1;
        if (commandDeg <= -max) sweep = 1;
        return Math.max(-max, Math.min(max, commandDeg + sweep * V2Constants.HIVE_SEARCH_DEG_PER_S * dt));
    }
}
