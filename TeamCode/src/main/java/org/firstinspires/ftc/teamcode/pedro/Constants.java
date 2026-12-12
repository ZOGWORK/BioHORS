package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * PedroPathing v3 setup for this robot.
 *
 * The Zenith auto drives with the follower built here. The MainHORS teleop
 * uses only the localizer (for aim); it drives the motors itself.
 *
 * Localizer: goBILDA Pinpoint odometry computer with TWO odometry pods
 * (one forward / X pod, one strafe / Y pod), the same setup the team runs.
 *
 * ============================================================================
 * The Pinpoint items below were MEASURED with the Pinpoint Tuner (Tuning
 * OpMode) on 2026-11-05. Re-run it if a pod is moved. Offsets are INCHES.
 * ============================================================================
 */
@Configurable
public class Constants {

    // ---- Pinpoint localizer config (2 odometry pods) ----
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        // V2 ROBOT, MEASURED by the Pedro Pinpoint Tuner on 2026-12-06 (the team): xPodOffset -4.683,
        // yPodOffset +0.589 in, Y pod REVERSED. That is the CAD's "other way round" case: the X
        // (forward) pod is the one about 4.7 in RIGHT of the centreline (CAD -4.66). The CAD
        // ("Main Brobot.step", 2026-12-03) had guessed x +4.75 / y +1.64 from the team's bottom view;
        // the tuner's y (0.59 in) is about 1 in behind the CAD's 1.55 to 1.64 in.
        // V1, MEASURED by the tuner on 2026-11-05 (robot retired): x -0.0313, y -4.6547.
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD); // CARRIED OVER (same pods)
        c.xPodOffset.set(-4.6834341935285435);   // MEASURED: Pedro Pinpoint Tuner, 2026-12-06
        c.yPodOffset.set(0.5886113174318329);    // MEASURED: Pedro Pinpoint Tuner, 2026-12-06
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);  // MEASURED: Pedro Pinpoint Tuner, 2026-12-06
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED); // MEASURED: Pedro Pinpoint Tuner, 2026-12-06
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // ---- Mecanum drivetrain config (same motors + directions as teleop) ----
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE); // MEASURED: Pedro Mecanum Tuner, 2026-11-05
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE); // MEASURED: driving the V2 robot, 2026-12-02 (was FORWARD on V1, which V2 replaced)
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD); // MEASURED: Pedro Mecanum Tuner, 2026-11-05
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD); // MEASURED: Pedro Mecanum Tuner, 2026-11-05
    });

    /** Pinpoint localizer: 2 odometry pods + IMU heading. */
    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    /** Mecanum drivetrain for the follower. */
    public static Mecanum createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    // ---- Foresight (path following) ----
    // MEASURED: Pedro Foresight Tuner on V2 with the turret, 2026-12-12 (the team re-ran Tuning OpMode ->
    // Foresight Tuner with the turret and its weight on; it prints these same fields). It replaces the
    // 2026-12-06 run from before the turret (forward 61.55 in/s, decel 44.0 in/s^2). Before that
    // that they were PLACEHOLDER (SET FROM SIM) for the SimLoop model: velocities 60 / 50,
    // decelerations 60 / 50, kP 0.04 + 0.12 / 0.06 + 0.15, coast 0.02, brake 0.05, heading 3.0.
    // Keep MAX_FORWARD/STRAFE and the decelerations equal to the V2 robot's
    // TeamCode/src/main/assets/autos/robot-v2.json kinematics.
    public static double MAX_FORWARD_IN_PER_S = 64.07108949080245;    // MEASURED: Pedro Foresight Tuner on V2 with the turret, 2026-12-12 (the team)
    public static double MAX_STRAFE_IN_PER_S = 52.62363775045061;    // MEASURED: Pedro Foresight Tuner on V2 with the turret, 2026-12-12 (the team)
    public static double FORWARD_DECEL_IN_PER_S2 = 33.152981627205726;  // MEASURED: Pedro Foresight Tuner on V2 with the turret, 2026-12-12 (the team)
    public static double STRAFE_DECEL_IN_PER_S2 = 65.42136195708318;    // MEASURED: Pedro Foresight Tuner on V2 with the turret, 2026-12-12 (the team)

    /** A fresh algorithm config (each follower owns one, since a path's speed cap edits it). */
    public static ForesightConfig foresightConfig() {
        return new ForesightConfig(c -> {
            // The tuner's layout: piecewise(secondary kP).put(2.5 in, primary kP). MEASURED: Pedro Foresight Tuner on V2 with the turret, 2026-12-12 (the team)
            c.forwardTranslational.set(Controller.piecewise(Controller.proportional(0.07671475836237998))
                    .put(2.5, Controller.proportional(0.2076327643085851)));
            c.strafeTranslational.set(Controller.piecewise(Controller.proportional(0.13197836583629058))
                    .put(2.5, Controller.proportional(0.3572067945267344)));
            c.coast.set(Controller.proportionalFeedforward(0.01693037414220783));    // MEASURED: Pedro Foresight Tuner on V2 with the turret, 2026-12-12 (the team)
            c.brake.set(Controller.proportionalFeedforward(0.014390818020876656));   // MEASURED: Pedro Foresight Tuner on V2 with the turret, 2026-12-12 (the team)
            c.headingFeedback.set(Controller.proportional(2.9259253303350237));      // MEASURED: Pedro Foresight Tuner on V2 with the turret, 2026-12-12 (the team)
            // A path ends only once the heading is within 3 deg (Pedro's default is 11 deg), so a
            // volley that follows a path starts facing the cell. PLACEHOLDER (SET FROM SIM).
            c.headingDeviationTolerance.set(Math.toRadians(3.0));
            // Braking: (linear, quadratic) for heading; (forward, strafe) for the two matrices. MEASURED: Pedro Foresight Tuner on V2 with the turret, 2026-12-12 (the team)
            // The heading quadratic came out NEGATIVE (-0.0101). Kept as measured. Pedro 3.0.2's
            // Foresight.getBrakeDisplacement predicts the heading still to come as
            // w*|w|*quadratic + w*linear (w in rad/s): with these numbers that rises to a peak of
            // 0.41 rad at 6.4 rad/s, shrinks above it, and turns the wrong way only past 12.7 rad/s.
            // It is 0.39 rad at 5 rad/s (robot-v2.json's PLACEHOLDER top turn rate), so it is sane
            // where the robot actually turns. NEEDS CHECKING if the robot ever turns faster than 6 rad/s.
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.12854023856369934, -0.010101216458483511));
            c.linearBrakeCoefficients.set(Matrix.diag(0.08308180670379572, 0.06929580054119842));
            c.quadraticBrakeCoefficients.set(Matrix.diag(8.704700746847981E-4, 0.001112065675954087));
            c.maxAchievableForwardVelocity.set(MAX_FORWARD_IN_PER_S);
            c.maxAchievableStrafeVelocity.set(MAX_STRAFE_IN_PER_S);
            c.naturalForwardDeceleration.set(FORWARD_DECEL_IN_PER_S2);
            c.naturalStrafeDeceleration.set(STRAFE_DECEL_IN_PER_S2);
        });
    }

    /**
     * Follower for path autos (the Zenith auto): Pinpoint localizer, mecanum drivetrain and
     * Foresight. The teleop does not use it; it reads the localizer directly.
     */
    public static Follower createFollower(HardwareMap hardwareMap, ForesightConfig config) {
        return new Follower(
                createLocalizer(hardwareMap),
                createDrivetrain(hardwareMap),
                new Foresight(config));
    }

    /** Follower with a fresh {@link #foresightConfig()}. */
    public static Follower createFollower(HardwareMap hardwareMap) {
        return createFollower(hardwareMap, foresightConfig());
    }
}
