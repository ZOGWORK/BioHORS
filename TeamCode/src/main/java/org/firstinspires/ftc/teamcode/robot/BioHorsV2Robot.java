package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.panels.PanelsPages;
import org.firstinspires.ftc.teamcode.subsystems.DriveController;
import org.firstinspires.ftc.teamcode.subsystems.FlowerBarController;
import org.firstinspires.ftc.teamcode.subsystems.GateController;
import org.firstinspires.ftc.teamcode.subsystems.IndicatorLights;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.IntakeCurrentSensor;
import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.PollenStack;
import org.firstinspires.ftc.teamcode.subsystems.ProfiledServo;
import org.firstinspires.ftc.teamcode.subsystems.SecondShooterMotor;
import org.firstinspires.ftc.teamcode.subsystems.ShooterController;
import org.firstinspires.ftc.teamcode.subsystems.TransferBallSensor;
import org.firstinspires.ftc.teamcode.subsystems.TransferController;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.TurretGuard;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * The V2 robot's hardware: mecanum drive, ONE pollen shooter on a turret, an intake
 * motor and a transfer motor. Built from one HardwareMap by the V2 teleop and the sim tests.
 *
 * The V1 robot (two shooters, two gates, flower bar) stays in {@link BioHorsRobot} until the
 * autos move over.
 */
public class BioHorsV2Robot {

    public final DriveController drive;
    public final IntakeController intake;
    public final TransferController transfer;
    public final IntakeCurrentSensor intakeFull;
    public final ShooterController shooter;
    /** Any pollen aboard, from the transfer's encoder (a stand-in until a sensor is fitted). */
    public final TransferBallSensor pollenAboard;
    /** 2 or 3 pollen aboard while collecting: eases the transfer off (V2Constants.TRANSFER_SAVER_ENABLED). */
    public final PollenStack stack = new PollenStack();
    private final DcMotorEx transferEncoder;
    private final DcMotor[] driveMotors;
    public final TurretController turret;
    public final GateController gate;
    /** Daisy-chained RGB lights on one PWM port: purple, green only when ready to shoot (IndicatorLights). */
    public final IndicatorLights lights;

    /** The flower bar (flowerLeft + flowerRight). Null if the config lacks EITHER servo: the bar
     *  needs both. {@link #flowerBarMissing} then says which. */
    public final FlowerBarController flowerBar;
    /** Why there is no flower bar (the hardware map's error, naming the missing servo), or null. */
    public final String flowerBarMissing;
    /** The hood servo. Null if the config has none or V2Constants.HOOD_ENABLED and SHOT_TABLE_ENABLED
     *  are both off (the hood stays where it is). */
    public final ProfiledServo hood;
    /** The angle last asked of the adjustable hood, degrees back from vertical; NaN until then. */
    private double hoodDeg = Double.NaN;

    /** The Pinpoint, for its device status. Null if the config has none. */
    public final GoBildaPinpointDriver pinpoint;

    /** The battery is read at most this often, seconds: each read is its own hub transaction (not in
     *  the bulk read, a few ms). The shooter's voltage-compensated feedforward uses it, so a faster
     *  read follows battery sag sooner (logs, 2026-12-12: 13.1 V down to about 10 V under load).
     *  SET BY HAND (the team, 2026-12-12: faster voltage compensation for the feedforward): 0.1 s,
     *  10 Hz; was V1's 0.25 s (BioHorsRobot.BATTERY_READ_PERIOD_S, unchanged). */
    public static double BATTERY_READ_PERIOD_S = 0.1;
    private final VoltageSensor batterySensor;
    private final ElapsedTime sinceBatteryRead = new ElapsedTime();
    private boolean voltsReadOnce = false;
    private double cachedVolts = Double.NaN;

    public BioHorsV2Robot(HardwareMap hardwareMap, Telemetry telemetry) {
        PanelsPages.sync();   // values typed into Panels since the last OpMode
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "backRight");
        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, V2Constants.INTAKE_NAME);
        DcMotorEx transferMotor = hardwareMap.get(DcMotorEx.class, V2Constants.TRANSFER_NAME);
        DcMotor shooterMotor = hardwareMap.get(DcMotor.class, V2Constants.SHOOTER_NAME);
        Servo turretServo = hardwareMap.get(Servo.class, V2Constants.TURRET_NAME);
        Servo gateServo = hardwareMap.get(Servo.class, V2Constants.GATE_NAME);
        Servo light = hardwareMap.get(Servo.class, V2Constants.LIGHT_NAME);

        // Optional devices: a config without them still runs the drive and the shooter.
        FlowerBarController bar = null;
        String barMissing = null;
        try {
            Servo fl = hardwareMap.get(Servo.class, MechanismConstants.FLOWER_BAR_LEFT_NAME);
            Servo fr = hardwareMap.get(Servo.class, MechanismConstants.FLOWER_BAR_RIGHT_NAME);
            // The wide pulse range first (V2Constants: 0.0 reaches lower than V1's), then V2's own
            // positions; the bar starts at INIT where it stows.
            PwmControl.PwmRange barRange = new PwmControl.PwmRange(
                    V2Constants.FLOWER_BAR_PWM_LOW_US, V2Constants.FLOWER_BAR_PWM_HIGH_US);
            if (fl instanceof PwmControl) ((PwmControl) fl).setPwmRange(barRange);
            if (fr instanceof PwmControl) ((PwmControl) fr).setPwmRange(barRange);
            bar = FlowerBarController.v2(fl, fr);
        } catch (Exception e) {
            barMissing = e.getMessage();
        }
        flowerBar = bar;
        flowerBarMissing = barMissing;
        Servo hoodServo = null;
        if (V2Constants.HOOD_ENABLED || V2Constants.SHOT_TABLE_ENABLED) {   // both off: no hood servo fitted
            try {
                hoodServo = hardwareMap.get(Servo.class, V2Constants.HOOD_NAME);
            } catch (Exception ignored) {
            }
        }
        hood = hoodServo == null ? null
                : new ProfiledServo(() -> V2Constants.HOOD_MAX_SPEED, () -> V2Constants.HOOD_MAX_ACCEL, hoodServo);

        GoBildaPinpointDriver pp = null;
        try {
            pp = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        } catch (Exception ignored) {
        }
        pinpoint = pp;
        VoltageSensor battery = null;
        try {
            battery = hardwareMap.voltageSensor.iterator().next();
        } catch (Exception ignored) {
        }
        batterySensor = battery;

        // Drive directions: the same as pedro/Constants. NEEDS MEASUREMENT on V2 (the drive motors
        // were remounted): run the Pedro Mecanum Tuner and copy what it finds into both places.
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);   // MEASURED: driving the V2 robot, 2026-12-02
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);
        driveMotors = new DcMotor[] {frontLeft, backLeft, frontRight, backRight};
        transferEncoder = transferMotor;
        for (DcMotor m : driveMotors) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        intakeMotor.setDirection(V2Constants.INTAKE_DIRECTION);
        transferMotor.setDirection(V2Constants.TRANSFER_DIRECTION);
        shooterMotor.setDirection(V2Constants.SHOOTER_DIRECTION);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        drive = new DriveController(frontLeft, frontRight, backLeft, backRight);
        intake = new IntakeController(intakeMotor);
        transfer = new TransferController(transferMotor);
        intakeFull = new IntakeCurrentSensor(intakeMotor);
        pollenAboard = new TransferBallSensor(transferMotor);
        shooter = new ShooterController(MechanismConstants.V2_SHOOTER, shooterMotor, telemetry, battery);
        shooter.setVoltageSource(this::batteryVolts); // share the existing bounded-rate Hub voltage read
        shooter.setSecondMotor(SecondShooterMotor.fromConfig(hardwareMap, (DcMotorEx) shooterMotor));
        turret = new TurretController(turretServo, TurretGuard.fromConfig(hardwareMap));
        gate = new GateController("Gate", gateServo, () -> V2Constants.GATE_OPEN, () -> V2Constants.GATE_CLOSED);
        lights = new IndicatorLights(light);
        // The hood has somewhere to be from INIT on: its lowest, the farthest shot's.
        if (V2Constants.SHOT_TABLE_ENABLED) setHoodDeg(V2Constants.HOOD_FLAT_DEG);
    }

    /** Once per loop: the shooter's velocity loop, the turret estimate and the full check. */
    public void updateMechanisms() {
        updateMechanisms(true);
    }

    /** Teleop supplies its own single light decision after match/ready cues are known. */
    public void updateMechanisms(boolean updateLights) {
        PanelsPages.sync();
        intakeFull.update(intake.getPower());
        pollenAboard.update(transfer.getPower());
        stack.update(intake.getPower(), transfer.getPower(), transferEncoder.getVelocity(), batteryVolts(), intakeFull.amps());
        shooter.update();
        updateServos();
        if (updateLights) lights.update(false);   // green means ready to shoot: callers that know pass it to lights.update
    }

    /** Every loop (updateMechanisms does it): the next step of each servo's motion profile. */
    public void updateServos() {
        turret.update();
        lights.setTurretJam(turret.jammed());
        if (hood != null) hood.update();
        if (flowerBar != null) flowerBar.update();
    }

    /** The drive motors roll free at zero power (practice) instead of braking (the default). */
    public void setDriveCoast(boolean coast) {
        for (DcMotor m : driveMotors) {
            m.setZeroPowerBehavior(coast ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    /** Everything off; the turret stays where it is. Call when the OpMode stops. */
    public void stop() {
        drive.stop();
        intake.stop();
        transfer.stop();
        shooter.setShooterOn(false);
        shooter.update();
        // No loops follow. The turret stays where it is, not thrown to the middle at full speed; the rest are
        // sent the whole way.
        gate.setClosed(true);
        if (hood != null) hood.finishMove();
        if (flowerBar != null) {
            flowerBar.setShooting(false);
            flowerBar.setDown(false);
            flowerBar.finishMove();
        }
    }

    /** Battery volts, read at most every BATTERY_READ_PERIOD_S; NaN with no voltage sensor. */
    public double batteryVolts() {
        if (batterySensor == null) return Double.NaN;
        if (!voltsReadOnce || sinceBatteryRead.seconds() >= BATTERY_READ_PERIOD_S) {
            voltsReadOnce = true;
            sinceBatteryRead.reset();
            try {
                cachedVolts = batterySensor.getVoltage();
            } catch (Exception e) {
                cachedVolts = Double.NaN;
            }
        }
        return cachedVolts;
    }

    /** The Pinpoint's status, or null if it is missing or cannot be read. */
    public GoBildaPinpointDriver.DeviceStatus pinpointStatus() {
        if (pinpoint == null) return null;
        try {
            return pinpoint.getDeviceStatus();
        } catch (Exception e) {
            return null;
        }
    }

    /** True when the Pinpoint reports READY. */
    public boolean pinpointReady() {
        return pinpointStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    /** The Pinpoint's status in words, with its light colour (goBILDA's user guide). */
    public String pinpointStatusText() {
        GoBildaPinpointDriver.DeviceStatus s = pinpointStatus();
        if (s == null) return pinpoint == null ? "MISSING (not in the config)" : "NO READING (check its cable)";
        switch (s) {
            case READY: return "READY (green)";
            case NOT_READY: return "STARTING UP (red)";
            case CALIBRATING: return "CALIBRATING, keep still (red)";
            case FAULT_NO_PODS_DETECTED: return "NO PODS DETECTED (purple): check both pod cables";
            case FAULT_X_POD_NOT_DETECTED: return "X POD NOT DETECTED (blue): check the forward pod's cable";
            case FAULT_Y_POD_NOT_DETECTED: return "Y POD NOT DETECTED (orange): check the sideways pod's cable";
            default: return s.name();
        }
    }

    /** Puts the hood at a servo position, if there is a hood servo. With SHOT_TABLE_ENABLED the servo
     *  is the adjustable hood's, where a bare position could be past its end stop: it goes to
     *  HOOD_AUTO_DEG instead. */
    public void setHood(double position) {
        if (V2Constants.SHOT_TABLE_ENABLED) setHoodDeg(V2Constants.HOOD_AUTO_DEG);
        else if (hood != null) hood.setPosition(position);
    }

    /** Puts the adjustable hood's servo at a bare position, for finding the shot table's points by hand
     *  (teleop/RegressionTeleOp, which keeps it near HOOD_POS_AT_25). Its angle is then not known. */
    public void setHoodServo(double position) {
        hoodDeg = Double.NaN;
        if (hood != null) hood.setPosition(position);
    }

    /** Tilts the adjustable hood to deg back from vertical, kept within HOOD_STEEP_DEG to HOOD_FLAT_DEG. */
    public void setHoodDeg(double deg) {
        hoodDeg = Math.max(V2Constants.HOOD_STEEP_DEG, Math.min(V2Constants.HOOD_FLAT_DEG, deg));
        double f = (hoodDeg - V2Constants.HOOD_STEEP_DEG) / (V2Constants.HOOD_FLAT_DEG - V2Constants.HOOD_STEEP_DEG);
        if (hood != null) {
            hood.setPosition(V2Constants.HOOD_POS_AT_15 + f * (V2Constants.HOOD_POS_AT_25 - V2Constants.HOOD_POS_AT_15));
        }
    }

    /** The angle last asked of the adjustable hood, degrees back from vertical; NaN if none yet. */
    public double getHoodDeg() {
        return hoodDeg;
    }
}
