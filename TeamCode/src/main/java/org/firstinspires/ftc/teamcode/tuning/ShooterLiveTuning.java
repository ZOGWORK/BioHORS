package org.firstinspires.ftc.teamcode.tuning;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.panels.PanelsPages;
import org.firstinspires.ftc.teamcode.subsystems.GateController;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.SecondShooterMotor;
import org.firstinspires.ftc.teamcode.subsystems.ShooterController;
import org.firstinspires.ftc.teamcode.subsystems.TransferController;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.TurretGuard;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.utilities.Edge;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;

import java.util.Locale;

/**
 * Tune the shooter's one or two motors by hand, live, from ONE Panels page (panels/Shooter): type a
 * number and the spinning wheel uses it in the next loop. The robot does not drive. gamepad1:
 *
 *   hold dpad left    only `shooter`, gently  \  check each direction first: the wheel must
 *   hold dpad right   only `shooter2`, gently /  throw the ball out, and the rpm must be +
 *   X                 spin at Shooter.targetRpm (both motors with Shooter.twoMotors on)
 *   B                 stop
 *   bumpers           target speed -50 / +50 rpm
 *   right trigger     collect;   hold Y: gate open and feed, to shoot real pollen
 *
 * A direction changed in Panels stops the wheel and is used from the next X, once the wheel is still.
 * The Driver Station lists what was changed, to be copied into the code. (The V2 Shooter Tuner is the
 * automatic one.) Without the turret, gate, intake or transfer in the configuration it still runs, for
 * a shooter on the bench.
 */
@TeleOp(name = "🐝 Shooter Live Tuning", group = "Tuning")
public class ShooterLiveTuning extends LinearOpMode {

    /** Power for the one-motor check, open loop. SET BY HAND: about a quarter speed, enough to see. */
    static final double CHECK_POWER = 0.25;
    /** One bumper press, rpm. SET BY HAND. */
    static final double STEP_RPM = 50.0;
    /** Each motor's current is its own request to the hub: read them this often, seconds. SET BY HAND. */
    static final double AMPS_PERIOD_S = 0.2;
    /** The screen and Panels are sent this often, seconds. SET BY HAND: 20 Hz, smooth on Panels' graph. */
    static final double SHOW_PERIOD_S = 0.05;

    private enum Mode { STOPPED, SPINNING, ONLY_SHOOTER, ONLY_SHOOTER2 }

    private DcMotorEx motor, motor2;       // motor2: null if the configuration has no shooter2
    private DcMotorSimple.Direction direction, direction2;   // what the motors are set to now
    private ShooterController shooter;     // null unless SPINNING: made fresh by every X, so no old fault
    private SecondShooterMotor second;     // null with twoMotors off
    private VoltageSensor battery;
    private double volts = Double.NaN;
    private Mode mode = Mode.STOPPED;
    private double amps = Double.NaN, amps2 = Double.NaN;
    private double lowestRpm = Double.NaN;

    @Override
    public void runOpMode() {
        PanelsPages.sync();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        motor = hardwareMap.get(DcMotorEx.class, V2Constants.SHOOTER_NAME);
        motor2 = find(DcMotorEx.class, V2Constants.SHOOTER_2_NAME);
        for (DcMotorEx m : new DcMotorEx[] {motor, motor2}) {
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        setDirections();
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;

        DcMotorEx intakeMotor = find(DcMotorEx.class, V2Constants.INTAKE_NAME);
        DcMotorEx transferMotor = find(DcMotorEx.class, V2Constants.TRANSFER_NAME);
        Servo gateServo = find(Servo.class, V2Constants.GATE_NAME);
        Servo turretServo = find(Servo.class, V2Constants.TURRET_NAME);
        if (intakeMotor != null) intakeMotor.setDirection(V2Constants.INTAKE_DIRECTION);
        if (transferMotor != null) transferMotor.setDirection(V2Constants.TRANSFER_DIRECTION);
        IntakeController intake = intakeMotor == null ? null : new IntakeController(intakeMotor);
        TransferController transfer = transferMotor == null ? null : new TransferController(transferMotor);
        GateController gate = gateServo == null ? null
                : new GateController("Gate", gateServo, () -> V2Constants.GATE_OPEN, () -> V2Constants.GATE_CLOSED);
        TurretController turret = turretServo == null ? null : new TurretController(turretServo, TurretGuard.fromConfig(hardwareMap));   // forward, gently

        TelemetryManager panels = null;
        try {
            panels = PanelsTelemetry.INSTANCE.getTelemetry();
        } catch (Throwable ignored) {   // not on a robot (the sim)
        }

        while (opModeInInit()) {
            if (turret != null) turret.update();
            PanelsPages.sync();
            telemetry.addLine("SHOOTER LIVE TUNING: open Panels, page \"Shooter\".");
            telemetry.addLine("Nothing spins until you press a button after PLAY.");
            telemetry.addData("shooter2", motor2 == null ? "NOT in the configuration" : "found");
            telemetry.update();
        }
        if (isStopRequested()) return;

        ElapsedTime clock = new ElapsedTime(), sinceAmps = new ElapsedTime(), sinceShow = new ElapsedTime();
        Edge x = new Edge(gamepad1.x), slower = new Edge(gamepad1.left_bumper), faster = new Edge(gamepad1.right_bumper);
        Edge feedEdge = new Edge(false);
        RlogTelemetry.start("ShooterLiveTuning", clock::seconds);
        RlogTelemetry.beginLoop();
        try {
            while (opModeIsActive()) {
                if (turret != null) turret.update();
                PanelsPages.sync();
                ShooterController.Config c = MechanismConstants.V2_SHOOTER;
                if (slower.rose(gamepad1.left_bumper)) c.targetRpm = Math.max(0.0, c.targetRpm - STEP_RPM);
                if (faster.rose(gamepad1.right_bumper)) c.targetRpm += STEP_RPM;

                boolean start = x.rose(gamepad1.x);
                boolean directionChanged = direction != V2Constants.SHOOTER_DIRECTION
                        || (motor2 != null && direction2 != V2Constants.SHOOTER_2_DIRECTION);
                if (directionChanged) {
                    if (mode != Mode.STOPPED) stopWheel();
                    if (still()) {
                        setDirections();
                        directionChanged = false;
                    }
                }
                if (directionChanged) {
                    start = false;   // still coasting the old way: driving it now would brake it hard
                } else if (gamepad1.b) {
                    stopWheel();
                } else if (gamepad1.dpad_left || gamepad1.dpad_right) {
                    Mode only = gamepad1.dpad_left ? Mode.ONLY_SHOOTER : Mode.ONLY_SHOOTER2;
                    if (mode != only) stopWheel();
                    mode = only;
                    motor.setPower(only == Mode.ONLY_SHOOTER ? CHECK_POWER : 0.0);
                    if (motor2 != null) motor2.setPower(only == Mode.ONLY_SHOOTER2 ? CHECK_POWER : 0.0);
                } else if (mode == Mode.ONLY_SHOOTER || mode == Mode.ONLY_SHOOTER2) {
                    stopWheel();   // the check runs only while held
                } else if (start) {
                    spinUp();
                }

                if (sinceAmps.seconds() >= AMPS_PERIOD_S) {
                    sinceAmps.reset();
                    amps = motor.getCurrent(CurrentUnit.AMPS);
                    amps2 = motor2 == null ? Double.NaN : motor2.getCurrent(CurrentUnit.AMPS);
                    volts = battery == null ? Double.NaN : battery.getVoltage();
                }
                if (mode == Mode.SPINNING) {
                    chooseSecond();
                    shooter.setTargetRpm(c.targetRpm);
                    shooter.update();
                }

                // Pollen: feed only at a spinning wheel's gate; collect with the gate shut.
                boolean feed = gamepad1.y && mode == Mode.SPINNING;
                boolean collect = !feed && gamepad1.right_trigger > 0.1;
                if (gate != null && feed == gate.isClosed()) gate.setClosed(!feed);
                if (intake != null) intake.setPower(feed ? V2Constants.INTAKE_FEED_POWER : collect ? IntakeController.INTAKE_POWER : 0.0);
                if (transfer != null) transfer.setPower(feed ? V2Constants.TRANSFER_FEED_POWER : collect ? V2Constants.TRANSFER_INTAKE_POWER : 0.0);

                double rpm = rpm(motor), rpm2 = motor2 == null ? Double.NaN : rpm(motor2);
                if (feedEdge.rose(feed)) lowestRpm = rpm;
                if (feed) lowestRpm = Math.min(lowestRpm, rpm);
                if (sinceShow.seconds() >= SHOW_PERIOD_S) {
                    sinceShow.reset();
                    show(rpm, rpm2, directionChanged);
                    graph(panels, rpm, rpm2);
                }
                RlogTelemetry.record("Tuning/targetRpm", mode == Mode.SPINNING ? c.targetRpm : 0.0);
                RlogTelemetry.record("Tuning/shooterRpm", rpm);
                RlogTelemetry.record("Tuning/shooter2Rpm", rpm2);
                RlogTelemetry.record("Tuning/power", motor.getPower());
                RlogTelemetry.record("Tuning/shooterAmps", amps);
                RlogTelemetry.record("Tuning/shooter2Amps", amps2);
                RlogTelemetry.endLoop();
                RlogTelemetry.beginLoop();
                idle();
            }
        } finally {
            stopWheel();   // STOP always cuts the power
            if (intake != null) intake.stop();
            if (transfer != null) transfer.stop();
            if (gate != null) gate.setClosed(true);
            RlogTelemetry.stop();
        }
    }

    /** The device, or null when the configuration has none by that name. */
    private <T> T find(Class<? extends T> type, String name) {
        try {
            return hardwareMap.get(type, name);
        } catch (RuntimeException e) {
            return null;
        }
    }

    private void setDirections() {
        direction = V2Constants.SHOOTER_DIRECTION;
        motor.setDirection(direction);
        direction2 = V2Constants.SHOOTER_2_DIRECTION;
        if (motor2 != null) motor2.setDirection(direction2);
    }

    private boolean still() {
        double limit = MechanismConstants.SHOOTER_ENCODER_DEAD_RPM;
        return Math.abs(rpm(motor)) < limit && (motor2 == null || Math.abs(rpm(motor2)) < limit);
    }

    private static double rpm(DcMotorEx m) {
        return m.getVelocity() * 60.0 / MechanismConstants.V2_SHOOTER.ticksPerRev;
    }

    private void spinUp() {
        if (mode == Mode.SPINNING && !shooter.encoderFault() && !shooter.secondMotorFault()) return;
        stopWheel();
        shooter = new ShooterController(MechanismConstants.V2_SHOOTER, motor, null, battery);
        shooter.setVoltageSource(() -> volts);
        shooter.setShooterOn(true);
        lowestRpm = Double.NaN;
        mode = Mode.SPINNING;
    }

    /** Shooter.twoMotors, live: the second motor joins or lets go while the wheel spins. */
    private void chooseSecond() {
        boolean want = V2Constants.SHOOTER_TWO_MOTORS && motor2 != null;
        if (want == (second != null)) return;
        if (second != null) second.stop();
        second = want ? new SecondShooterMotor(motor, motor2) : null;
        shooter.setSecondMotor(second);
    }

    private void stopWheel() {
        motor.setPower(0.0);
        if (motor2 != null) motor2.setPower(0.0);
        shooter = null;
        second = null;
        mode = Mode.STOPPED;
    }

    private void show(double rpm, double rpm2, boolean waiting) {
        ShooterController.Config c = MechanismConstants.V2_SHOOTER;
        switch (mode) {
            case SPINNING:
                telemetry.addLine(String.format(Locale.ROOT, "SPINNING on %s: %.0f of %.0f rpm  %s",
                        second == null ? "ONE motor" : "TWO motors", rpm, c.targetRpm, shooter.isAtTarget() ? "AT SPEED" : ""));
                break;
            case ONLY_SHOOTER:
                telemetry.addLine("ONLY shooter: does the wheel throw the ball OUT?" + sign(rpm, "shooterReversed"));
                break;
            case ONLY_SHOOTER2:
                telemetry.addLine(motor2 == null ? "shooter2 is NOT in the configuration"
                        : "ONLY shooter2: does the wheel throw the ball OUT?" + sign(rpm2, "shooter2Reversed"));
                break;
            default:
                telemetry.addLine(waiting ? "DIRECTION CHANGED: wait for the wheel to stop, then press X" : "STOPPED: press X to spin");
        }
        if (shooter != null && shooter.encoderFault()) {
            telemetry.addLine(shooter.encoderReversed()
                    ? "!! shooter's encoder counts BACKWARDS: check shooterReversed. X tries again"
                    : "!! shooter's encoder reads nothing: check its cable. X tries again");
        }
        if (shooter != null && shooter.secondMotorFault()) {
            telemetry.addLine("!! THE MOTORS FIGHT, shooter2 is off: flip shooter2Reversed. X tries again");
        }
        if (V2Constants.SHOOTER_TWO_MOTORS && motor2 == null) telemetry.addLine("!! twoMotors is on, but there is no shooter2");
        telemetry.addLine(String.format(Locale.ROOT, "shooter    %5.0f rpm  %4.1f A  power %.2f", rpm, amps, motor.getPower()));
        if (motor2 != null) {
            telemetry.addLine(String.format(Locale.ROOT, "shooter2  %5.0f rpm  %4.1f A  power %.2f", rpm2, amps2, motor2.getPower()));
        }
        if (!Double.isNaN(lowestRpm)) telemetry.addData("Lowest while feeding", "%.0f rpm", lowestRpm);
        if (Double.isFinite(volts)) telemetry.addData("Battery", "%.1f V", volts);
        if (c.gainScheduleRpm != null && c.targetRpm < c.gainScheduleRpm[c.gainScheduleRpm.length - 1]) {
            telemetry.addLine(String.format(Locale.ROOT, "Under %.0f rpm, kP kI kD are softened for idling",
                    c.gainScheduleRpm[c.gainScheduleRpm.length - 1]));
        }
        telemetry.addLine("X spin | B stop | bumpers -/+50 | hold dpad L / R: one motor | RT collect | hold Y shoot");
        java.util.List<String> changes = PanelsPages.changes();
        if (!changes.isEmpty()) telemetry.addLine("CHANGED, lost at a restart. Write down:");
        for (String line : changes) telemetry.addLine("  " + line);
        telemetry.update();
    }

    private static String sign(double rpm, String setting) {
        if (Math.abs(rpm) < MechanismConstants.SHOOTER_ENCODER_DEAD_RPM) return "";
        return rpm > 0 ? "  If not, flip " + setting : "  Its encoder reads BACKWARDS: check its cable";
    }

    private void graph(TelemetryManager panels, double rpm, double rpm2) {
        if (panels == null) return;
        try {
            panels.addData("target", mode == Mode.SPINNING ? MechanismConstants.V2_SHOOTER.targetRpm : 0.0);
            panels.addData("shooter", rpm);
            if (motor2 != null) panels.addData("shooter2", rpm2);
            panels.addData("power", motor.getPower());
            panels.addData("shooterAmps", amps);
            if (motor2 != null) panels.addData("shooter2Amps", amps2);
            panels.update();
        } catch (Throwable ignored) {   // never stop the wheel's loop for the dashboard
        }
    }
}
