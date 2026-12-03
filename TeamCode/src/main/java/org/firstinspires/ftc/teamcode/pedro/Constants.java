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
        // V2 ROBOT, MEASURED FROM CAD ("Main Brobot.step", 2026-12-03): the two 4-bar pods sit
        // 1.55 / 1.64 in ahead of the drive centre (midway between the four mecanum wheels), one
        // 4.75 in LEFT of the centreline and one 4.66 in RIGHT. Which pod is which: the team's CAD
        // bottom view (2026-11-28) put the X (forward) pod on the LEFT, the Y (strafe) pod on the right.
        //   X (forward) pod: 4.75 in LEFT of centre  -> xPodOffset +4.75
        //   Y (strafe) pod:  1.64 in FORWARD of centre -> yPodOffset +1.64
        // (The earlier APPROX 6.2 / 2.1 scaled the screenshot by an 18 in frame; V2's is 16.9 x 13.2.)
        // NEEDS CONFIRMATION: run the Pedro Pinpoint Tuner on V2. If the pods are the other way
        // round, xPodOffset becomes -4.66 and yPodOffset +1.55.
        // V1, MEASURED by the tuner on 2026-11-05 (robot retired): x -0.0313, y -4.6547.
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD); // CARRIED OVER (same pods)
        c.xPodOffset.set(4.75);   // MEASURED FROM CAD
        c.yPodOffset.set(1.64);   // MEASURED FROM CAD
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD); // CARRIED OVER: NEEDS MEASUREMENT
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD); // CARRIED OVER: NEEDS MEASUREMENT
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
    // Every value below is a PLACEHOLDER until the Foresight Tuner runs on the robot (Tuning
    // OpMode -> Foresight Tuner); it prints these same fields. The values were SET FROM SIM:
    // chosen so the follower drives the SimLoop model (TeamCode/src/test/.../sim/BioHorsSim)
    // cleanly, which says nothing about the real robot.
    // Keep MAX_FORWARD/STRAFE and the decelerations equal to autos/robot.json's kinematics.
    public static double MAX_FORWARD_IN_PER_S = 60.0;          // PLACEHOLDER (SET FROM SIM)
    public static double MAX_STRAFE_IN_PER_S = 50.0;           // PLACEHOLDER (SET FROM SIM)
    public static double FORWARD_DECEL_IN_PER_S2 = 60.0;       // PLACEHOLDER (SET FROM SIM)
    public static double STRAFE_DECEL_IN_PER_S2 = 50.0;        // PLACEHOLDER (SET FROM SIM)

    /** A fresh algorithm config (each follower owns one, since a path's speed cap edits it). */
    public static ForesightConfig foresightConfig() {
        return new ForesightConfig(c -> {
            c.forwardTranslational.set(Controller.piecewise(Controller.proportional(0.04))
                    .put(2.5, Controller.proportional(0.12)));            // PLACEHOLDER (SET FROM SIM)
            c.strafeTranslational.set(Controller.piecewise(Controller.proportional(0.06))
                    .put(2.5, Controller.proportional(0.15)));            // PLACEHOLDER (SET FROM SIM)
            c.coast.set(Controller.proportionalFeedforward(0.02));        // PLACEHOLDER (SET FROM SIM)
            c.brake.set(Controller.proportionalFeedforward(0.05));        // PLACEHOLDER (SET FROM SIM)
            c.headingFeedback.set(Controller.proportional(3.0));          // PLACEHOLDER (SET FROM SIM)
            // A path ends only once the heading is within 3 deg (Pedro's default is 11 deg), so a
            // volley that follows a path starts facing the cell. PLACEHOLDER (SET FROM SIM).
            c.headingDeviationTolerance.set(Math.toRadians(3.0));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06, 0.004));      // PLACEHOLDER
            c.linearBrakeCoefficients.set(Matrix.diag(0.08, 0.1));              // PLACEHOLDER
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015, 0.002));       // PLACEHOLDER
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
