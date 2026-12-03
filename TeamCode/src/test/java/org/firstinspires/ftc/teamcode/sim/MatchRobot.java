package org.firstinspires.ftc.teamcode.sim;

import org.horizon36596.simloop.plant.MecanumDrivePlant;

import java.util.function.UnaryOperator;

/**
 * What {@link BiobuzzMatch} reads from a simulated robot: only the WORLD (plants, the motors' real
 * power, the servos' real positions), never what the robot code believes. {@link BioHorsSim} (V1:
 * two intake motors, two shooters, fixed shooter) and {@link BioHorsV2Sim} (V2: intake + transfer,
 * one shooter on a turret) both implement it, so one match harness scores either robot.
 */
interface MatchRobot {

    /** The chassis plant: the robot's true field pose (inches, radians, field frame). */
    MecanumDrivePlant chassis();

    /** Field structure the chassis cannot drive through (see BioHorsSim.blocker). */
    void setBlocker(UnaryOperator<double[]> blocker);

    /** Every intake stage is really running inward (power above 0.1): a pollen at the mouth comes in. */
    boolean intakeRunningIn();

    /** The intake stages' commanded powers, for the AUTO power checks. */
    double[] intakePowers();

    /** The first intake stage's real speed, ticks/s (drawing only). */
    double intakeVelocityTicksPerS();

    /** Four pollen pressing on the rollers: a load, fraction of motor torque against pulling in. */
    void setIntakeLoad(double torqueFractionIn);

    /** The pollen gate is commanded open (the servo's commanded position). */
    boolean gateCommandedOpen();

    /** The pollen gate is really open (the servo plant's position). */
    boolean gateReallyOpen();

    /** The pollen flywheel's true speed, rpm. */
    double pollenShooterRpm();

    /** The other flywheel's true speed, rpm, or 0 if there is none (drawing only). */
    double nectarShooterRpm();

    /** The flower bar servos' real positions, servo units: {left, right}. */
    double flowerLeftPosition();

    double flowerRightPosition();

    /** The flower bar's DOWN and STOWED commands for this robot (left servo; the right one is 1 - p). */
    double flowerBarDown();

    double flowerBarStowed();

    /**
     * The direction a launch leaves in, radians, field frame, for a chassis at heading h: V1 shoots
     * straight ahead, V2 adds the turret's real angle.
     */
    double aimHeading(double chassisHeading);

    /**
     * Field position {x, y, z} and velocity {vx, vy, vz} of a pollen launched now from a chassis at
     * (x, y, h) moving at (vx, vy) (physics mode).
     */
    double[] pollenLaunch(double x, double y, double h, double robotVx, double robotVy);

    /**
     * The intake powers the auto must run at: {feed (gate open), carry (gate shut)}. NaN skips the
     * check for that case.
     */
    double[] autoIntakePowers();

    /**
     * This robot's own AdvantageScope model parts (Field/RobotComponents), in its config.json order,
     * with the pollen flywheel turned spinRad; null to use BiobuzzMatch's V1 parts (Robot_BioHORS).
     */
    default org.psilynx.psikit.core.wpi.math.Pose3d[] robotComponents(double pollenSpinRad) {
        return null;
    }
}
