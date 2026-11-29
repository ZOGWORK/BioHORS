package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.fakehardware.FakeGoBildaPinpoint;
import org.horizon36596.simloop.fakehardware.FakeHardwareMap;
import org.horizon36596.simloop.fakehardware.FakeMotor;
import org.horizon36596.simloop.fakehardware.FakeServo;
import org.horizon36596.simloop.fakehardware.FakeVoltageSensor;
import org.horizon36596.simloop.plant.MecanumDrivePlant;

/**
 * The V2 robot in SimLoop: a fake device under every name BioHorsV2Robot and pedro/Constants look
 * up (V2Constants' names), the same mecanum plant and fake Pinpoint as {@link BioHorsSim}, the
 * intake, transfer and shooter motors, the two turret servos, the gate and the two RGB lights.
 *
 * The lights and servos have no plant: a light shows whatever pulse it is sent, so the fake
 * servo's commanded position and pulse ARE what the light shows.
 *
 * NUMBERS: nothing here is measured; the drive and intake numbers are BioHorsSim's PLACEHOLDERs.
 */
public final class BioHorsV2Sim {

    private static final double MM_PER_IN = 25.4;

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
    public final FakeServo lightLeft = new FakeServo();
    public final FakeServo lightRight = new FakeServo();
    public final FakeVoltageSensor battery = new FakeVoltageSensor(12.0);
    public final MecanumDrivePlant drivePlant;

    public BioHorsV2Sim() {
        for (int i = 0; i < 4; i++) {
            driveMotors[i] = new FakeMotor(BioHorsSim.DRIVE_MAX_TICKS_PER_S, BioHorsSim.DRIVE_RESPONSE_PER_S,
                    BioHorsSim.DRIVE_TICKS_PER_REV);
            hardwareMap.register(BioHorsSim.DRIVE_NAMES[i], driveMotors[i]);
        }
        pinpoint.setPhysicalPodMount(BioHorsSim.X_POD_OFFSET_IN * MM_PER_IN, BioHorsSim.Y_POD_OFFSET_IN * MM_PER_IN,
                GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD,
                BioHorsSim.POD_TICKS_PER_MM);
        hardwareMap.register("pinpoint", pinpoint);
        hardwareMap.register(V2Constants.INTAKE_NAME, intake);
        hardwareMap.register(V2Constants.TRANSFER_NAME, transfer);
        hardwareMap.register(V2Constants.SHOOTER_NAME, shooter);
        hardwareMap.register(V2Constants.TURRET_LEFT_NAME, turretLeft);
        hardwareMap.register(V2Constants.TURRET_RIGHT_NAME, turretRight);
        hardwareMap.register(V2Constants.GATE_NAME, gate);
        hardwareMap.register(V2Constants.LIGHT_LEFT_NAME, lightLeft);
        hardwareMap.register(V2Constants.LIGHT_RIGHT_NAME, lightRight);
        hardwareMap.register("battery", battery);
        drivePlant = new MecanumDrivePlant(driveMotors, BioHorsSim.DRIVETRAIN);
    }

    /**
     * Load on the intake rollers, fraction of motor torque against pulling in (four stacked pollen
     * pressing back). INTAKE_DIRECTION is FORWARD, so the raw sign is the same as in.
     */
    public void setIntakeLoad(double torqueFractionIn) {
        intake.setExternalTorqueFraction(-torqueFractionIn);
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
        pinpoint.moveChassisTo(drivePlant.getX() * MM_PER_IN, drivePlant.getY() * MM_PER_IN,
                drivePlant.getHeading());
    }
}
