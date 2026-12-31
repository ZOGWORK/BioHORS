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
 * fake Pinpoint with V2's pods, the intake, transfer and shooter motors, the turret servo, the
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
    // ----- Pinpoint pods: where they really sit. MEASURED (Pedro Pinpoint Tuner, 2026-12-06; the
    // same as pedro/Constants): the forward pod right of the centre, the strafe pod ahead of it,
    // the strafe pod's encoder reversed. -----
    static final double X_POD_OFFSET_IN = -4.6834341935285435;
    static final double Y_POD_OFFSET_IN = 0.5886113174318329;

    /** V2's chassis: BioHorsSim's motors on V2's wheel layout. */
    public static final DrivetrainSimConfig DRIVETRAIN = new DrivetrainSimConfig() {
        @Override public double trackWidth() { return TRACK_WIDTH_IN; }
        @Override public double wheelBase() { return WHEEL_BASE_IN; }
        @Override public double wheelRadius() { return BioHorsSim.WHEEL_RADIUS_IN; }
        @Override public double ticksPerInch() { return BioHorsSim.DRIVE_TICKS_PER_INCH; }
        // Speeds and coasting decelerations MEASURED on V2 (Pedro Foresight Tuner, 2026-12-06; the
        // same numbers as pedro/Constants), so the sim robot drives like the tuned one.
        @Override public double maxVelocityTicksPerSecond() {
            return org.firstinspires.ftc.teamcode.pedro.Constants.MAX_FORWARD_IN_PER_S * BioHorsSim.DRIVE_TICKS_PER_INCH;
        }
        @Override public double maxLateralVelocityTicksPerSecond() {
            return org.firstinspires.ftc.teamcode.pedro.Constants.MAX_STRAFE_IN_PER_S * BioHorsSim.DRIVE_TICKS_PER_INCH;
        }
        @Override public double naturalForwardDecelerationInchesPerSecondSquared() {
            return org.firstinspires.ftc.teamcode.pedro.Constants.FORWARD_DECEL_IN_PER_S2;
        }
        @Override public double naturalLateralDecelerationInchesPerSecondSquared() {
            return org.firstinspires.ftc.teamcode.pedro.Constants.STRAFE_DECEL_IN_PER_S2;
        }
        @Override public double maxAccel() { return BioHorsSim.DRIVE_RESPONSE_PER_S; }   // PLACEHOLDER (not measured)
        /** [FL, FR, BL, BR]: frontLeft and backLeft reversed in software (MEASURED on V2, 2026-12-02). */
        @Override public double[] wheelMountingSigns() { return new double[] {-1.0, 1.0, -1.0, 1.0}; }
        @Override public double fieldHalfWidth() { return 70.674; }
        @Override public double fieldHalfHeight() { return 70.674; }
    };

    /** The turret servo: an Axon MAX MK2 at V2Constants' speed over its SERVO_RANGE_DEG of travel. */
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
    /** MEASURED (the team, 2026-12-12): FORWARD launches on the robot (V2Constants.SHOOTER_DIRECTION),
     *  so +1 here records the robot, not only the code's choice. */
    static final double SHOOTER_MOUNT_SIGN = 1.0;
    /** The V2 flywheel's top speed at full power, ticks/s. CALIBRATED FROM ROBOT (the V2 Auto-Tune's
     *  kF sweep, 2026-12-11, Photo 2: MechanismConstants.V2_SHOOTER.ffReferenceMaxTicksPerSec at 12 V), not the
     *  bare motor's 2800 SPEC: the flywheel's load slows it. */
    static final double SHOOTER_MAX_TICKS_PER_S = 1889.1;
    /** The shooter. Its velocity reads exactly unless a test sets a hub-like window
     *  (shooter.setVelocityWindowS(HubVelocityFakeMotor.HUB_VELOCITY_WINDOW_S): whole counts over
     *  50 ms, about 43 rpm steps, as the robot's log shows). Exact by default: at the hub's steps
     *  the full-speed gains (kP 0.02, kD 0.000602) ring around 3150, as on the robot, until the
     *  shooter is re-tuned. */
    public final HubVelocityFakeMotor shooter;
    /** The adjustable-hood shooter's second motor (looked up only with SHOOTER_TWO_MOTORS). Its own
     *  plant: the sim does not join the two shafts, so it checks the commands, not the added torque. */
    public final FakeMotor shooter2;
    public final FakeServo turretServo = new FakeServo();
    public final FakeServo gate = new FakeServo();
    public final FakeServo hood = new FakeServo();
    public static class FailingFlowerServo extends FakeServo {
        public boolean failNextWrite;
        @Override public void setPosition(double position) {
            if (failNextWrite) { failNextWrite=false; throw new IllegalStateException("injected flower I/O failure"); }
            super.setPosition(position);
        }
    }
    public final FailingFlowerServo flowerLeft = new FailingFlowerServo();
    public final FakeServo flowerRight = new FakeServo();
    /** One PWM output drives the entire daisy chain. */
    public static class CountingLight extends FakeServo {
        public int writes;
        /** Every position written, in order. */
        public final java.util.List<Double> written = new java.util.ArrayList<>();
        @Override public void setPosition(double position) { writes++; written.add(position); super.setPosition(position); }
    }
    public final CountingLight light = new CountingLight();
    public static class CountingVoltageSensor extends FakeVoltageSensor {
        public int reads;
        CountingVoltageSensor() { super(12.0); }
        @Override public double getVoltage() { reads++; return super.getVoltage(); }
    }
    public final CountingVoltageSensor battery = new CountingVoltageSensor();
    public final MecanumDrivePlant drivePlant;
    public final PositionalServoPlant gatePlant;
    public final PositionalServoPlant turretPlant;
    public final PositionalServoPlant hoodPlant;
    /** The same hood servo as the adjustable hood's torque servo (the turret servo's model, near enough: a finer deadband). */
    public final PositionalServoPlant adjustableHoodPlant;
    public final PositionalServoPlant flowerLeftPlant;
    public final PositionalServoPlant flowerRightPlant;

    /** Field structure the chassis cannot drive through (see BioHorsSim.blocker). */
    public UnaryOperator<double[]> blocker;

    public BioHorsV2Sim() {
        this(BioHorsSim.SHOOTER_RESPONSE_PER_S);
    }

    /** With a heavier or lighter shooter wheel: how fast it follows its power, 1/s. */
    public BioHorsV2Sim(double shooterResponsePerS) {
        shooter = new HubVelocityFakeMotor(SHOOTER_MAX_TICKS_PER_S, shooterResponsePerS, BioHorsSim.SHOOTER_TICKS_PER_REV);
        shooter2 = new FakeMotor(SHOOTER_MAX_TICKS_PER_S, shooterResponsePerS, BioHorsSim.SHOOTER_TICKS_PER_REV);
        for (int i = 0; i < 4; i++) {
            driveMotors[i] = new FakeMotor(BioHorsSim.DRIVE_MAX_TICKS_PER_S, BioHorsSim.DRIVE_RESPONSE_PER_S,
                    BioHorsSim.DRIVE_TICKS_PER_REV);
            hardwareMap.register(BioHorsSim.DRIVE_NAMES[i], driveMotors[i]);
        }
        pinpoint.setPhysicalPodMount(X_POD_OFFSET_IN * MM_PER_IN, Y_POD_OFFSET_IN * MM_PER_IN,
                GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED,
                BioHorsSim.POD_TICKS_PER_MM);
        hardwareMap.register("pinpoint", pinpoint);
        hardwareMap.register(V2Constants.INTAKE_NAME, intake);
        hardwareMap.register(V2Constants.TRANSFER_NAME, transfer);
        hardwareMap.register(V2Constants.SHOOTER_NAME, shooter);
        hardwareMap.register("shooter2", shooter2);   // literal: the config name the team will use
        // Literal: the config name the robot must use (it was "turretLeft" until 2026-12-28).
        hardwareMap.register("turretServo", turretServo);
        hardwareMap.register(V2Constants.GATE_NAME, gate);
        hardwareMap.register("hoodServo", hood);       // literal: the name in the robot's configuration
        hardwareMap.register(MechanismConstants.FLOWER_BAR_LEFT_NAME, flowerLeft);
        hardwareMap.register(MechanismConstants.FLOWER_BAR_RIGHT_NAME, flowerRight);
        // Literal wiring name: changing the robot lookup must not silently change this fixture.
        hardwareMap.register("light", light);
        hardwareMap.register("battery", battery);
        drivePlant = new MecanumDrivePlant(driveMotors, DRIVETRAIN);
        gatePlant = new PositionalServoPlant(gate, BioHorsSim.GATE);
        turretPlant = new PositionalServoPlant(turretServo, TURRET);
        // The robot is set up with the turret centred (every OpMode centres it when it stops), not
        // at an end stop: start the plant and the servo there.
        turretServo.setPosition(V2Constants.TURRET_CENTRE_POS);
        turretPlant.setPosition(turretRawForward());
        hoodPlant = new PositionalServoPlant(hood, BioHorsSim.GATE);
        adjustableHoodPlant = new PositionalServoPlant(hood, TURRET);
        flowerLeftPlant = new PositionalServoPlant(flowerLeft, BioHorsSim.GATE);
        flowerRightPlant = new PositionalServoPlant(flowerRight, BioHorsSim.GATE);
        // The robot starts inside the 18 in sizing cube with the flower bar folded up (STOWED), not
        // down: start the bar's servos and plants there.
        for (FakeServo bar : new FakeServo[] {flowerLeft, flowerRight}) bar.setPosition(V2Constants.FLOWER_BAR_STOWED);
        flowerLeftPlant.setPosition(V2Constants.FLOWER_BAR_STOWED);
        flowerRightPlant.setPosition(V2Constants.FLOWER_BAR_STOWED);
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
        adjustableHoodPlant.update(dt);
        flowerLeftPlant.update(dt);
        flowerRightPlant.update(dt);
    }

    /**
     * How the real turret is built: a rising PHYSICAL servo position (what the servo does with no
     * direction setting) turns the turret COUNTER-CLOCKWISE seen from above, with the Axon (the team,
     * 2026-12-31: with it REVERSED, as the old goBILDA servos needed, the turret went to the opposite side).
     * The robot code is not told this; it is why V2Constants does not reverse the turret servo.
     */
    static final boolean TURRET_RAW_RISE_TURNS_CW = false;

    /** The physical servo position the gears were meshed at: where Turret Mesh's INIT holds the
     *  servo with the shooter forward, given the code's direction setting. */
    static double turretRawForward() {
        return V2Constants.TURRET_DIRECTION == com.qualcomm.robotcore.hardware.Servo.Direction.REVERSE
                ? 1.0 - V2Constants.TURRET_CENTRE_POS : V2Constants.TURRET_CENTRE_POS;
    }

    /** The turret's true angle, degrees, CCW from the robot's forward (0 = the shooter forward). */
    public double turretDeg() {
        double rawDeg = (turretPlant.getPosition() - turretRawForward()) * V2Constants.SERVO_RANGE_DEG;
        double servoDeg = TURRET_RAW_RISE_TURNS_CW ? -rawDeg : rawDeg;
        return servoDeg * V2Constants.TURRET_DEG_PER_SERVO_DEG;
    }

    /** True: the robot has the adjustable-hood shooter ("Main Zeke V3.step"): its hood gearing, its exit
     *  point (ShotModel.adjustableExit) and its 3D model. False: the fixed-hood V2. */
    public boolean adjustableHood = true;   // on the robot since 2026-12-29 (V2Constants.SHOT_TABLE_ENABLED)

    /** The hood's true angle, degrees back from vertical: the minimum plus the servo's travel. */
    public double hoodDeg() {
        // How this sim's hood is built: 1:1 gears on a 300 deg servo (MEASURED FROM CAD, SPEC), with
        // the farthest shot's 25 deg at 0.5 (SET BY HAND, the team, 2026-12-29) and steeper below it, held by its stops at 15 and 25 deg. Its own numbers,
        // so a wrong V2Constants.HOOD_POS_AT_* shows as a wrong angle here.
        if (adjustableHood) return Math.max(15.0, Math.min(25.0, 25.0 + (adjustableHoodPlant.getPosition() - 0.5) * 300.0));
        return V2Constants.HOOD_MIN_DEG + hoodPlant.getPosition() * HOOD_TRAVEL_DEG;
    }

    /** How far the hood tilts over its servo's full travel, degrees. PLACEHOLDER: NEEDS MEASUREMENT. */
    static final double HOOD_TRAVEL_DEG = 20.0;

    public double shooterRpm() {
        // Positive here is the launching direction, MEASURED on the robot (SHOOTER_MOUNT_SIGN).
        return SHOOTER_MOUNT_SIGN * shooter.getPhysicalVelocityTicksPerSecond() * 60.0 / BioHorsSim.SHOOTER_TICKS_PER_REV;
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
    @Override public double flowerBarDown() { return V2Constants.FLOWER_BAR_DOWN; }
    @Override public double flowerBarStowed() { return V2Constants.FLOWER_BAR_STOWED; }
    @Override public double aimHeading(double chassisHeading) { return chassisHeading + Math.toRadians(turretDeg()); }

    @Override public double[] pollenLaunch(double x, double y, double h, double vx, double vy) {
        // The ball leaves from over the turret pivot, along the turret's direction, at the hood's angle.
        double aim = aimHeading(h);
        double px = x + Math.cos(h) * V2Constants.TURRET_X_OFFSET_IN;
        double py = y + Math.sin(h) * V2Constants.TURRET_X_OFFSET_IN;
        if (adjustableHood) {
            double[] e = ShotModel.adjustableExit(hoodDeg());
            return ShotModel.launch(px, py, aim, shooterRpm(), e[0], 0.0, e[1], 90.0 - hoodDeg(), vx, vy);
        }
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
    // The joints and the parts' poses live in the robot code (RlogTelemetry.v2Components), so the
    // robot's own match log and the sim draw the model the same way. The sim feeds the TRUE angles.

    @Override public org.psilynx.psikit.core.wpi.math.Pose3d[] robotComponents(double pollenSpinRad) {
        if (adjustableHood) {
            return org.firstinspires.ftc.teamcode.utilities.RlogTelemetry.v3Components(turretDeg(), pollenSpinRad,
                    org.firstinspires.ftc.teamcode.utilities.RlogTelemetry.flowerBarSwingRad(flowerLeftPlant.getPosition()), hoodDeg());
        }
        return org.firstinspires.ftc.teamcode.utilities.RlogTelemetry.v2Components(turretDeg(), pollenSpinRad,
                org.firstinspires.ftc.teamcode.utilities.RlogTelemetry.flowerBarSwingRad(flowerLeftPlant.getPosition()));
    }

    static boolean gateOpenAt(double position) {
        return Math.abs(position - V2Constants.GATE_OPEN) < Math.abs(position - V2Constants.GATE_CLOSED);
    }
}
