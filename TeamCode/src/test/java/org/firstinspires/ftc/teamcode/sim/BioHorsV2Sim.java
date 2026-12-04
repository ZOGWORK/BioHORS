package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.config.DrivetrainSimConfig;
import org.horizon36596.simloop.config.PositionalServoSimConfig;
import org.horizon36596.simloop.fakehardware.FakeGoBildaPinpoint;
import org.horizon36596.simloop.fakehardware.FakeHardwareMap;
import org.horizon36596.simloop.fakehardware.FakeMotor;
import org.horizon36596.simloop.fakehardware.FakeServo;
import org.horizon36596.simloop.fakehardware.FakeVoltageSensor;
import org.horizon36596.simloop.plant.MecanumDrivePlant;
import org.horizon36596.simloop.plant.PositionalServoPlant;

import java.util.function.UnaryOperator;

/**
 * The V2 robot in SimLoop: a fake device under every name BioHorsV2Robot and pedro/Constants look
 * up (V2Constants' names, and the V1 flower bar names), a mecanum plant with V2's wheel layout, a
 * fake Pinpoint with V2's pods, the intake, transfer and shooter motors, the two turret servos, the
 * hood, the gate, the flower bar and the two RGB lights.
 *
 * Geometry is MEASURED FROM CAD ("Main Brobot.step", 2026-12-03, docs/ROBOT_CAD.md's V2 section).
 * Motor and servo dynamics are BioHorsSim's PLACEHOLDERs.
 *
 * The lights have no plant: a light shows whatever pulse it is sent. The gate, turret, hood and
 * flower bar each have a servo plant, so the match sees where they really are, not the command.
 */
public final class BioHorsV2Sim implements MatchRobot {

    private static final double MM_PER_IN = 25.4;

    // ----- Chassis, MEASURED FROM CAD: 104 mm mecanum wheels at CAD x 2.05 / 11.50, y 1.23 / 10.97 -----
    static final double TRACK_WIDTH_IN = 9.74;   // MEASURED FROM CAD (wheel centres, left to right)
    static final double WHEEL_BASE_IN = 9.45;    // MEASURED FROM CAD (wheel centres, front to back)
    // ----- Pinpoint pods, MEASURED FROM CAD (same as pedro/Constants) -----
    static final double X_POD_OFFSET_IN = 4.75;  // the forward pod, left of the centre
    static final double Y_POD_OFFSET_IN = 1.64;  // the strafe pod, ahead of the centre

    /** V2's chassis: BioHorsSim's motors on V2's wheel layout. */
    public static final DrivetrainSimConfig DRIVETRAIN = new DrivetrainSimConfig() {
        @Override public double trackWidth() { return TRACK_WIDTH_IN; }
        @Override public double wheelBase() { return WHEEL_BASE_IN; }
        @Override public double wheelRadius() { return BioHorsSim.WHEEL_RADIUS_IN; }
        @Override public double ticksPerInch() { return BioHorsSim.DRIVE_TICKS_PER_INCH; }
        @Override public double maxVelocityTicksPerSecond() { return BioHorsSim.DRIVE_MAX_TICKS_PER_S; }
        @Override public double maxAccel() { return BioHorsSim.DRIVE_RESPONSE_PER_S; }
        /** [FL, FR, BL, BR]: frontLeft and backLeft reversed in software (MEASURED on V2, 2026-12-02). */
        @Override public double[] wheelMountingSigns() { return new double[] {-1.0, 1.0, -1.0, 1.0}; }
        @Override public double fieldHalfWidth() { return 70.674; }
        @Override public double fieldHalfHeight() { return 70.674; }
    };

    /** A turret servo: goBILDA torque servo, ~240 deg/s at 6 V (SPEC-derived, V2Constants) over 300 deg of travel. */
    static final PositionalServoSimConfig TURRET = new PositionalServoSimConfig() {
        @Override public double timeConstant() { return 0.05; }    // PLACEHOLDER
        @Override public double maxSpeed() { return V2Constants.TURRET_SPEED_DEG_PER_S / V2Constants.SERVO_RANGE_DEG; }
        @Override public double minPosition() { return 0.0; }
        @Override public double maxPosition() { return 1.0; }
        @Override public double positionAtCommandZero() { return 0.0; }
        @Override public double positionAtCommandOne() { return 1.0; }
        @Override public double commandDeadband() { return 0.002; } // PLACEHOLDER
    };

    public final FakeHardwareMap hardwareMap = new FakeHardwareMap();
    public final FakeMotor[] driveMotors = new FakeMotor[4];
    public final FakeGoBildaPinpoint pinpoint = new FakeGoBildaPinpoint();
    public final FakeMotor intake = new FakeMotor(BioHorsSim.INTAKE_MAX_TICKS_PER_S, BioHorsSim.INTAKE_RESPONSE_PER_S);
    public final FakeMotor transfer = new FakeMotor(BioHorsSim.INTAKE_MAX_TICKS_PER_S, BioHorsSim.INTAKE_RESPONSE_PER_S);
    public final FakeMotor shooter = new FakeMotor(BioHorsSim.SHOOTER_MAX_TICKS_PER_S,
            BioHorsSim.SHOOTER_RESPONSE_PER_S, BioHorsSim.SHOOTER_TICKS_PER_REV);
    public final FakeServo turretLeft = new FakeServo();
    public final FakeServo turretRight = new FakeServo();
    public final FakeServo gate = new FakeServo();
    public final FakeServo hood = new FakeServo();
    public final FakeServo flowerLeft = new FakeServo();
    public final FakeServo flowerRight = new FakeServo();
    public final FakeServo lightLeft = new FakeServo();
    public final FakeServo lightRight = new FakeServo();
    public final FakeVoltageSensor battery = new FakeVoltageSensor(12.0);
    public final MecanumDrivePlant drivePlant;
    public final PositionalServoPlant gatePlant;
    public final PositionalServoPlant turretPlant;
    public final PositionalServoPlant hoodPlant;
    public final PositionalServoPlant flowerLeftPlant;
    public final PositionalServoPlant flowerRightPlant;

    /** Field structure the chassis cannot drive through (see BioHorsSim.blocker). */
    public UnaryOperator<double[]> blocker;

    public BioHorsV2Sim() {
        for (int i = 0; i < 4; i++) {
            driveMotors[i] = new FakeMotor(BioHorsSim.DRIVE_MAX_TICKS_PER_S, BioHorsSim.DRIVE_RESPONSE_PER_S,
                    BioHorsSim.DRIVE_TICKS_PER_REV);
            hardwareMap.register(BioHorsSim.DRIVE_NAMES[i], driveMotors[i]);
        }
        pinpoint.setPhysicalPodMount(X_POD_OFFSET_IN * MM_PER_IN, Y_POD_OFFSET_IN * MM_PER_IN,
                GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD,
                BioHorsSim.POD_TICKS_PER_MM);
        hardwareMap.register("pinpoint", pinpoint);
        hardwareMap.register(V2Constants.INTAKE_NAME, intake);
        hardwareMap.register(V2Constants.TRANSFER_NAME, transfer);
        hardwareMap.register(V2Constants.SHOOTER_NAME, shooter);
        hardwareMap.register(V2Constants.TURRET_LEFT_NAME, turretLeft);
        hardwareMap.register(V2Constants.TURRET_RIGHT_NAME, turretRight);
        hardwareMap.register(V2Constants.GATE_NAME, gate);
        hardwareMap.register(V2Constants.HOOD_NAME, hood);
        hardwareMap.register(MechanismConstants.FLOWER_BAR_LEFT_NAME, flowerLeft);
        hardwareMap.register(MechanismConstants.FLOWER_BAR_RIGHT_NAME, flowerRight);
        hardwareMap.register(V2Constants.LIGHT_LEFT_NAME, lightLeft);
        hardwareMap.register(V2Constants.LIGHT_RIGHT_NAME, lightRight);
        hardwareMap.register("battery", battery);
        drivePlant = new MecanumDrivePlant(driveMotors, DRIVETRAIN);
        gatePlant = new PositionalServoPlant(gate, BioHorsSim.GATE);
        turretPlant = new PositionalServoPlant(turretLeft, TURRET);
        // The robot is set up with the turret centred (every OpMode centres it when it stops), not
        // at an end stop: start the plant and both servos there.
        turretLeft.setPosition(V2Constants.TURRET_CENTRE_POS);
        turretRight.setPosition(V2Constants.TURRET_CENTRE_POS);
        turretPlant.setPosition(turretRawForward());
        hoodPlant = new PositionalServoPlant(hood, BioHorsSim.GATE);
        flowerLeftPlant = new PositionalServoPlant(flowerLeft, BioHorsSim.GATE);
        flowerRightPlant = new PositionalServoPlant(flowerRight, BioHorsSim.GATE);
        // The robot starts inside the 18 in sizing cube with the flower bar folded up (STOWED), not
        // down: start the bar's servos and plants there.
        for (FakeServo bar : new FakeServo[] {flowerLeft, flowerRight}) bar.setPosition(MechanismConstants.FLOWER_BAR_STOWED);
        flowerLeftPlant.setPosition(MechanismConstants.FLOWER_BAR_STOWED);
        flowerRightPlant.setPosition(MechanismConstants.FLOWER_BAR_STOWED);
    }

    /**
     * Load on the intake rollers, fraction of motor torque against pulling in (four stacked pollen
     * pressing back). INTAKE_DIRECTION is FORWARD, so the raw sign is the same as in.
     */
    public void setIntakeLoad(double torqueFractionIn) {
        intake.setExternalTorqueFraction(-torqueFractionIn);
    }

    /**
     * Load on the transfer, fraction of motor torque against pulling in: pollen in the transfer
     * pushed against the closed gate. TRANSFER_DIRECTION is FORWARD, so the raw sign is the same
     * as in. How much a real pollen loads it is NOT measured; tests pick a clear value.
     */
    public void setTransferLoad(double torqueFractionIn) {
        transfer.setExternalTorqueFraction(-torqueFractionIn);
    }

    /** Steady intake current at full power under this load, amps: what the team reads off
     *  "Intake amps" to calibrate INTAKE_EMPTY_AMPS / INTAKE_FULL_AMPS. */
    public static double steadyIntakeAmps(double torqueFractionIn) {
        FakeMotor m = new FakeMotor(BioHorsSim.INTAKE_MAX_TICKS_PER_S, BioHorsSim.INTAKE_RESPONSE_PER_S);
        m.setPower(1.0);
        m.setExternalTorqueFraction(-torqueFractionIn);
        for (int i = 0; i < 100; i++) m.update(0.02);
        return m.getCurrent(CurrentUnit.AMPS);
    }

    public void placeAt(double xIn, double yIn, double headingRad) {
        drivePlant.setPose(xIn, yIn, headingRad);
        pinpoint.attachChassisAt(xIn * MM_PER_IN, yIn * MM_PER_IN, headingRad);
    }

    /** The world's response to one tick of robot code. Pass to OpModeRunner.eachTick. */
    public void step(double dt) {
        drivePlant.update(dt);
        if (blocker != null) {
            double[] at = {drivePlant.getX(), drivePlant.getY(), drivePlant.getHeading()};
            double[] to = blocker.apply(at);
            if (to != at) drivePlant.setPose(to[0], to[1], to[2]);
        }
        pinpoint.moveChassisTo(drivePlant.getX() * MM_PER_IN, drivePlant.getY() * MM_PER_IN,
                drivePlant.getHeading());
        gatePlant.update(dt);
        turretPlant.update(dt);
        hoodPlant.update(dt);
        flowerLeftPlant.update(dt);
        flowerRightPlant.update(dt);
    }

    /**
     * How the real turret is built: a rising PHYSICAL servo position (what the servo does with no
     * direction setting) turns the turret CLOCKWISE seen from above. MEASURED (the team,
     * 2026-12-03: with both servos FORWARD, Turret Mesh's dpad left turned the turret right). The
     * robot code is not told this; it is why V2Constants reverses both turret servos.
     */
    static final boolean TURRET_RAW_RISE_TURNS_CW = true;

    /** The physical servo position the gears were meshed at: where Turret Mesh's INIT holds the
     *  servo with the shooter forward, given the code's direction setting. */
    static double turretRawForward() {
        return V2Constants.TURRET_LEFT_DIRECTION == com.qualcomm.robotcore.hardware.Servo.Direction.REVERSE
                ? 1.0 - V2Constants.TURRET_CENTRE_POS : V2Constants.TURRET_CENTRE_POS;
    }

    /** The turret's true angle, degrees, CCW from the robot's forward (0 = the shooter forward). */
    public double turretDeg() {
        double rawDeg = (turretPlant.getPosition() - turretRawForward()) * V2Constants.SERVO_RANGE_DEG;
        double servoDeg = TURRET_RAW_RISE_TURNS_CW ? -rawDeg : rawDeg;
        return servoDeg * V2Constants.TURRET_DEG_PER_SERVO_DEG;
    }

    /** The hood's true angle, degrees back from vertical: the minimum plus the servo's travel. */
    public double hoodDeg() {
        return V2Constants.HOOD_MIN_DEG + hoodPlant.getPosition() * HOOD_TRAVEL_DEG;
    }

    /** How far the hood tilts over its servo's full travel, degrees. PLACEHOLDER: NEEDS MEASUREMENT. */
    static final double HOOD_TRAVEL_DEG = 20.0;

    public double shooterRpm() {
        return shooter.getPhysicalVelocityTicksPerSecond() * 60.0 / BioHorsSim.SHOOTER_TICKS_PER_REV;
    }

    // ------------------------------------------------------------------ MatchRobot (V2)

    @Override public MecanumDrivePlant chassis() { return drivePlant; }
    @Override public void setBlocker(UnaryOperator<double[]> b) { blocker = b; }
    /** Both stages in: the intake takes a pollen only with the transfer pulling it up too. */
    @Override public boolean intakeRunningIn() { return intake.getPower() > 0.1 && transfer.getPower() > 0.1; }
    @Override public double[] intakePowers() { return new double[] {intake.getPower(), transfer.getPower()}; }
    @Override public double intakeVelocityTicksPerS() { return intake.getVelocity(); }
    @Override public boolean gateCommandedOpen() { return gateOpenAt(gate.getPosition()); }
    @Override public boolean gateReallyOpen() { return gateOpenAt(gatePlant.getPosition()); }
    @Override public double pollenShooterRpm() { return shooterRpm(); }
    @Override public double nectarShooterRpm() { return 0.0; }
    @Override public double flowerLeftPosition() { return flowerLeftPlant.getPosition(); }
    @Override public double flowerRightPosition() { return flowerRightPlant.getPosition(); }
    @Override public double flowerBarDown() { return MechanismConstants.FLOWER_BAR_DOWN; }
    @Override public double flowerBarStowed() { return MechanismConstants.FLOWER_BAR_STOWED; }
    @Override public double aimHeading(double chassisHeading) { return chassisHeading + Math.toRadians(turretDeg()); }

    @Override public double[] pollenLaunch(double x, double y, double h, double vx, double vy) {
        // The ball leaves from over the turret pivot, along the turret's direction, at the hood's angle.
        double aim = aimHeading(h);
        double px = x + Math.cos(h) * V2Constants.TURRET_X_OFFSET_IN;
        double py = y + Math.sin(h) * V2Constants.TURRET_X_OFFSET_IN;
        return ShotModel.launch(px, py, aim, shooterRpm(), SHOT_EXIT_FORWARD_IN, 0.0, SHOT_EXIT_UP_IN,
                90.0 - hoodDeg(), vx, vy);
    }

    /** Where the ball leaves, from the turret pivot along the shot, inches. APPROX FROM CAD: the
     *  72 mm Rhino wheel's top (CAD z 8.39) plus the ball's radius, 0.75 in behind the pivot. */
    static final double SHOT_EXIT_FORWARD_IN = -0.75, SHOT_EXIT_UP_IN = 14.1;

    @Override public double[] autoIntakePowers() {
        // The V2 auto runs both stages at full power while collecting and feeding.
        return new double[] {Double.NaN, Double.NaN};
    }

    // ---- AdvantageScope model (advantagescope/Robot_BioHORS_V2, from "Main Brobot.step") ----
    // The joints step_to_glb_v2.py printed, robot frame inches. MEASURED FROM CAD.
    static final double[] TURRET_JOINT_IN = {-0.209, 0.002, 7.931};
    static final double[] FLYWHEEL_JOINT_IN = {-0.756, 0.002, 11.261};
    static final double[] FLOWER_BAR_JOINT_IN = {7.483, 0.022, 5.197};
    /** The bar swings this far forward from STOWED (the CAD's pose) to DOWN. CARRIED OVER: V1's
     *  flower mech, the same parts (BiobuzzMatch.FLOWER_BAR_STOWED_RAISE_RAD). */
    static final double FLOWER_BAR_SWING_RAD = Math.toRadians(90.0) * 0.75 / 0.65;

    @Override public org.psilynx.psikit.core.wpi.math.Pose3d[] robotComponents(double pollenSpinRad) {
        double t = Math.toRadians(turretDeg()), c = Math.cos(t), s = Math.sin(t);
        double fx = FLYWHEEL_JOINT_IN[0] - TURRET_JOINT_IN[0], fy = FLYWHEEL_JOINT_IN[1] - TURRET_JOINT_IN[1];
        double down = MechanismConstants.FLOWER_BAR_DOWN, stowed = MechanismConstants.FLOWER_BAR_STOWED;
        double bar = (stowed - flowerLeftPlant.getPosition()) / (stowed - down) * FLOWER_BAR_SWING_RAD;
        return new org.psilynx.psikit.core.wpi.math.Pose3d[] {
                part(TURRET_JOINT_IN[0], TURRET_JOINT_IN[1], TURRET_JOINT_IN[2], 0.0, t),
                // The flywheel rides the turret: its axle swings about the turret's axis, then it spins
                // about that axle (the ball goes out over its top, so the top moves forward: +spin).
                part(TURRET_JOINT_IN[0] + c * fx - s * fy, TURRET_JOINT_IN[1] + s * fx + c * fy,
                        FLYWHEEL_JOINT_IN[2], pollenSpinRad, t),
                // Positive about +y swings the bar's top forward and down.
                part(FLOWER_BAR_JOINT_IN[0], FLOWER_BAR_JOINT_IN[1], FLOWER_BAR_JOINT_IN[2], bar, 0.0)};
    }

    /** A model part posed at (fwd, left, up) inches: turned pitch about +y, then yaw about +z. */
    private static org.psilynx.psikit.core.wpi.math.Pose3d part(double fwd, double left, double up, double pitch, double yaw) {
        double m = 0.0254;
        return new org.psilynx.psikit.core.wpi.math.Pose3d(
                new org.psilynx.psikit.core.wpi.math.Translation3d(fwd * m, left * m, up * m),
                new org.psilynx.psikit.core.wpi.math.Rotation3d(0.0, pitch, yaw));
    }

    static boolean gateOpenAt(double position) {
        return Math.abs(position - V2Constants.GATE_OPEN) < Math.abs(position - V2Constants.GATE_CLOSED);
    }
}
