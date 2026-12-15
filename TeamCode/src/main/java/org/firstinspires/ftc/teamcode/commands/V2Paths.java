package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.auto.AutoPoses;
import org.firstinspires.ftc.teamcode.auto.TwoTipV2Auto;
import org.firstinspires.ftc.teamcode.auto.V2AutoPoses;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * The path helpers the V2 autos share, moved out of TwoTipV2Auto / OneTipV2Auto / CornerParkV2Auto
 * unchanged so the Ivy rewrites build exactly the same Pedro paths. Pure functions: nothing here
 * talks to the follower; hand the result to {@link DriveLeg}.
 *
 * Every point given as "RED" is mirrored for the alliance with {@link AutoPoses#of}. No new numbers:
 * speeds and the braking constraint are the autos' own Panels fields, passed in or read from them.
 */
public final class V2Paths {

    private V2Paths() {
    }

    /** A path capped at a fraction of the robot's top speed ({@link Constants#MAX_FORWARD_IN_PER_S}).
     *  The fraction is clamped to [0.05, 1], as the autos always did. */
    public static Path capped(ForesightConfig foresight, Path path, double speedFraction) {
        double f = Math.max(0.05, Math.min(1.0, speedFraction));
        return path.with(foresight.maxVelocityConstraint.at(f * Constants.MAX_FORWARD_IN_PER_S));
    }

    /** {@link #capped} plus the park legs' early braking
     *  ({@link TwoTipV2Auto#PARK_DECEL_CONSTRAINT}), so the robot stops on the spot. */
    public static Path cappedBraking(ForesightConfig foresight, Path path, double speedFraction) {
        return capped(foresight, path, speedFraction)
                .with(foresight.maxDecelerationConstraint.at(TwoTipV2Auto.PARK_DECEL_CONSTRAINT));
    }

    /** One linear turn from one heading to another, the short way round (radians). The same as
     *  TwoTipV2Auto.turn. */
    public static Interpolator turn(double from, double to) {
        return Interpolator.linear(from, from + Math.atan2(Math.sin(to - from), Math.cos(to - from)));
    }

    /** A Bezier curve from a start (already this alliance's), through RED control points, to a RED
     *  end. The same as TwoTipV2Auto.curve. Give it a heading rule before following it. */
    public static Path curve(Alliance alliance, Pose start, Pose[] redControls, Pose redEnd) {
        Pose[] pts = new Pose[redControls.length + 2];
        pts[0] = start;
        for (int i = 0; i < redControls.length; i++) pts[i + 1] = AutoPoses.of(alliance, redControls[i]);
        pts[pts.length - 1] = AutoPoses.of(alliance, redEnd);
        return Paths.curve(pts);
    }

    /**
     * The V2 park leg from wherever the robot is (OneTipV2Auto's and TwoTipV2Auto's TO_PARK, which
     * were the same): out to the lane west of the hive ({@link V2AutoPoses#PARK_LANE_X}), along it to
     * the park's line, then in to {@link V2AutoPoses#PARK}, turning once to face east; at
     * {@link TwoTipV2Auto#DRIVE_SPEED}, braking early into the spot. Build it when the leg starts
     * (from the pose then), e.g. {@code DriveLeg.follow(follower, () -> V2Paths.parkLeg(...))}.
     */
    public static Path parkLeg(ForesightConfig foresight, Alliance alliance, Pose at) {
        Pose[] controls = {new Pose(V2AutoPoses.PARK_LANE_X, AutoPoses.of(alliance, at).y()),
                new Pose(V2AutoPoses.PARK_LANE_X, V2AutoPoses.PARK.y())};
        Path leg = curve(alliance, at, controls, V2AutoPoses.PARK)
                .heading(turn(at.heading(), AutoPoses.heading(alliance, V2AutoPoses.PARK.heading())));
        return cappedBraking(foresight, leg, TwoTipV2Auto.DRIVE_SPEED);
    }
}
