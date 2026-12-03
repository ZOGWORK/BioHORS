package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.DriveController;
import org.firstinspires.ftc.teamcode.subsystems.FlowerBarController;
import org.firstinspires.ftc.teamcode.subsystems.GateController;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.IntakeJamGuard;
import org.firstinspires.ftc.teamcode.subsystems.IntakeLoadSensor;
import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.ShooterController;

import java.util.List;

/**
 * Owns this robot's hardware and builds every subsystem from one HardwareMap. The teleop, the
 * Zenith auto robot and the SimLoop tests all construct one of these, so the hardware names,
 * motor directions and modes are written down exactly once.
 *
 * It does NOT build a localizer or a Pedro follower: the teleop and the auto each own one
 * (see pedro/Constants), so two objects never read the Pinpoint in the same loop.
 */
@Configurable
public class BioHorsRobot {

    public final DcMotor frontLeft;
    public final DcMotor backLeft;
    public final DcMotor frontRight;
    public final DcMotor backRight;

    public final DriveController drive;
    public final IntakeController intake;
    /** Pollen count from the intake's encoders (both intake motors). */
    public final IntakeLoadSensor intakeLoad;
    /** Teleop jam clearing: reverses a stalled intake briefly (both intake motors' encoders). */
    public final IntakeJamGuard intakeJam;
    public final ShooterController pollenShooter;
    public final ShooterController nectarShooter;
    public final GateController pollenGate;
    public final GateController nectarGate;
    public final FlowerBarController flowerBar;

    /** The battery voltage sensor, for the low-battery warning. Null if the config has none. */
    private final VoltageSensor battery;

    /** How often the battery voltage is read, seconds: a hub ADC read is not in the bulk read and
     *  costs a few ms, and the voltage moves slowly. SET BY HAND. */
    public static double BATTERY_READ_PERIOD_S = 0.25;
    private final List<LynxModule> hubs;
    private final ElapsedTime sinceBatteryRead = new ElapsedTime();
    private double cachedVolts = Double.NaN;
    private boolean voltsReadOnce = false;   // a failed read (NaN) also waits for the period
    private boolean manualBulkReads = false;

    /** The Pinpoint, for its device status. Null if the config has none. */
    public final GoBildaPinpointDriver pinpoint;

    public BioHorsRobot(HardwareMap hardwareMap, Telemetry telemetry) {
        // Bulk read: one read per hub per loop instead of per device.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backRight = hardwareMap.get(DcMotor.class, "backRight");
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");

        DcMotorEx intakeLeft = hardwareMap.get(DcMotorEx.class, "intakeLeft");
        DcMotorEx intakeRight = hardwareMap.get(DcMotorEx.class, "intakeRight");
        DcMotor pollenShooterMotor = hardwareMap.get(DcMotor.class, MechanismConstants.POLLEN_SHOOTER_NAME); //shooterRight
        DcMotor nectarShooterMotor = hardwareMap.get(DcMotor.class, MechanismConstants.NECTAR_SHOOTER_NAME); //shooterLeft
        Servo pollenGateServo = hardwareMap.get(Servo.class, MechanismConstants.POLLEN_GATE_NAME); //gateRight
        Servo nectarGateServo = hardwareMap.get(Servo.class, MechanismConstants.NECTAR_GATE_NAME); //gateLeft
        Servo flowerLeftServo = hardwareMap.get(Servo.class, MechanismConstants.FLOWER_BAR_LEFT_NAME); //flowerLeft
        Servo flowerRightServo = hardwareMap.get(Servo.class, MechanismConstants.FLOWER_BAR_RIGHT_NAME); //flowerRight

        GoBildaPinpointDriver pp = null;
        try {
            pp = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        } catch (Exception ignored) {
        }
        pinpoint = pp;

        VoltageSensor batterySensor = null;
        try {
            batterySensor = hardwareMap.voltageSensor.iterator().next();
        } catch (Exception ignored) {
        }

        battery = batterySensor;

        // Directions: frontLeft and backLeft reversed, the right two forward (same as pedro/Constants; set by
        // testing on the robot). Shooter directions come from MechanismConstants and still need verifying.
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        // MEASURED: driving the V2 chassis, 2026-12-02. There is one chassis: V2 replaced V1
        // (2026-11-28), so this V1 code (the autos) drives the V2 drive motors too.
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);
        pollenShooterMotor.setDirection(MechanismConstants.POLLEN_SHOOTER_DIRECTION);
        nectarShooterMotor.setDirection(MechanismConstants.NECTAR_SHOOTER_DIRECTION);
        intakeLeft.setDirection(DcMotor.Direction.REVERSE);
        intakeRight.setDirection(DcMotor.Direction.REVERSE);

        // Drive brakes so the robot holds still when sticks center; intakes plain.
        // ShooterController sets the shooter modes itself.
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Plain power on the drive: a mode left at RUN_USING_ENCODER by an earlier OpMode caps the
        // wheels below full speed. The Pinpoint does odometry, so the wheel encoders are not needed.
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        drive = new DriveController(frontLeft, frontRight, backLeft, backRight);
        intake = new IntakeController(intakeLeft, intakeRight);
        intakeLoad = new IntakeLoadSensor(intakeLeft, intakeRight);
        intakeJam = new IntakeJamGuard(intakeLeft, intakeRight);
        pollenShooter = new ShooterController(
                MechanismConstants.POLLEN_SHOOTER, pollenShooterMotor, telemetry, batterySensor);
        nectarShooter = new ShooterController(
                MechanismConstants.NECTAR_SHOOTER, nectarShooterMotor, telemetry, batterySensor);
        // Both shooters' feedforward uses the one cached reading, not a sensor read each.
        pollenShooter.setVoltageSource(this::batteryVolts);
        nectarShooter.setVoltageSource(this::batteryVolts);
        // Positions are read at each command, so Panels edits reach the servos.
        pollenGate = new GateController("Pollen", pollenGateServo,
                () -> MechanismConstants.POLLEN_GATE_OPEN, () -> MechanismConstants.POLLEN_GATE_CLOSED);
        nectarGate = new GateController("Nectar", nectarGateServo,
                () -> MechanismConstants.NECTAR_GATE_OPEN, () -> MechanismConstants.NECTAR_GATE_CLOSED);
        flowerBar = new FlowerBarController(flowerLeftServo, flowerRightServo,
                () -> MechanismConstants.FLOWER_BAR_STOWED, () -> MechanismConstants.FLOWER_BAR_DOWN,
                () -> MechanismConstants.FLOWER_BAR_SHOOTING);
    }

    /**
     * Switch to one bulk read per hub per loop: every encoder read in the loop comes from it, so
     * two readers of the same motor (the jam guard and the pollen count) cost nothing extra. The
     * caller must then call {@link #beginLoop()} at the top of every loop, or reads go stale.
     */
    public void useManualBulkReads() {
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        manualBulkReads = true;
    }

    /** Top of each loop: drop last loop's bulk read (manual mode only). */
    public void beginLoop() {
        if (!manualBulkReads) return;
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    /** Battery volts, read at most every BATTERY_READ_PERIOD_S; NaN if there is no voltage sensor
     *  or it fails. */
    public double batteryVolts() {
        if (battery == null) return Double.NaN;
        if (!voltsReadOnce || sinceBatteryRead.seconds() >= BATTERY_READ_PERIOD_S) {
            voltsReadOnce = true;
            try {
                cachedVolts = battery.getVoltage();
            } catch (Exception e) {
                cachedVolts = Double.NaN;
            }
            sinceBatteryRead.reset();
        }
        return cachedVolts;
    }

    /** True when the Pinpoint reports READY. False if it is missing, calibrating or faulted. */
    public boolean pinpointReady() {
        if (pinpoint == null) return false;
        try {
            return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        } catch (Exception e) {
            return false;
        }
    }

    /** Run once per loop: both shooters' velocity loops, and the intake's pollen count. */
    public void updateMechanisms() {
        intakeLoad.update(intake.getPower());
        pollenShooter.update();
        nectarShooter.update();
    }

    /** Everything off, gates shut and the bar stowed (no pollen rolls out after the match). Call
     *  when the OpMode stops. */
    public void stop() {
        drive.stop();
        intake.stop();
        pollenGate.setClosed(true);
        nectarGate.setClosed(true);
        flowerBar.setShooting(false);
        flowerBar.setDown(false);
        pollenShooter.setShooterOn(false);
        nectarShooter.setShooterOn(false);
        pollenShooter.update();
        nectarShooter.update();
    }
}
