package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.utilities.PreMatchCheck;
import org.firstinspires.ftc.teamcode.utilities.RobotSounds;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Pit check for the V2 robot. Press PLAY with the robot on a stand (wheels off the ground is not
 * needed: the drive does not move) and NO pollen aboard. It runs every mechanism once, by itself:
 *
 *   1. Pinpoint, battery, shooter at rest, flower bar servos (the same lines as the pre-match check)
 *   2. Intake motor: runs, and its encoder must see it move              (OK / !!)
 *   3. Transfer motor: runs, and its encoder must see it move            (OK / !!)
 *   4. Shooter: spins to CHECK_RPM, and its encoder must read it          (OK / !!)
 *   5. Gate: opens, then shuts                                           (WATCH)
 *   6. Turret: 90 deg left, 90 deg right, forward                        (WATCH)
 *   7. Flower bar: down, then stowed                                     (WATCH)
 *   8. Lights: red, green, blue, purple, white                           (WATCH)
 *
 * "OK" and "!!" lines are checked by the code; "WATCH" lines are for you to see happen. The list
 * stays on the Driver Hub until STOP. A "!!" on an encoder usually means the encoder cable is
 * unplugged or in the wrong port.
 */
@TeleOp(name = "Systems Check", group = "Setup")
public class SystemsCheck extends LinearOpMode {

    /** How long each motor runs in its check, s. SET BY HAND: long enough to reach speed. */
    public static double MOTOR_STEP_S = 1.0;
    /** A motor at full power whose encoder reads less than this is called broken, ticks/s.
     *  SET BY HAND: far above encoder noise (0) and far below any working motor (thousands). */
    public static double MIN_SPIN_TICKS_PER_S = 300.0;
    /** The shooter's check speed, flywheel rpm. SET BY HAND: half speed, quiet in the pit. */
    public static double CHECK_RPM = 1500.0;
    /** The shooter passes at this fraction of CHECK_RPM or more. SET BY HAND. */
    public static double SHOOTER_PASS_FRACTION = 0.8;
    /** How long the shooter gets to reach CHECK_RPM, s. SET BY HAND. */
    public static double SHOOTER_STEP_S = 3.0;
    /** How long each watched position is held, s. SET BY HAND: long enough to see. */
    public static double WATCH_HOLD_S = 1.0;
    /** The turret's swing each way in the check, deg. SET BY HAND: well inside both limits. */
    public static double TURRET_SWING_DEG = 90.0;

    private BioHorsV2Robot robot;
    private final List<String> results = new ArrayList<>();
    private String step = "";

    @Override
    public void runOpMode() {
        robot = new BioHorsV2Robot(hardwareMap, telemetry);
        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, V2Constants.INTAKE_NAME);
        DcMotorEx transferMotor = hardwareMap.get(DcMotorEx.class, V2Constants.TRANSFER_NAME);
        Servo lightLeft = hardwareMap.get(Servo.class, V2Constants.LIGHT_LEFT_NAME);
        Servo lightRight = hardwareMap.get(Servo.class, V2Constants.LIGHT_RIGHT_NAME);
        // A sound as each step starts (not a match, so sounds are fine here).
        RobotSounds sounds = new RobotSounds(hardwareMap);
        sounds.preload();

        while (opModeInInit()) {
            if (robot.pinpoint != null) robot.pinpoint.update();   // the status is read by update()
            telemetry.addLine("SYSTEMS CHECK: robot on a stand, no pollen aboard, hands clear.");
            telemetry.addLine("Press PLAY. Every mechanism moves by itself, one at a time.");
            for (String l : PreMatchCheck.lines(robot)) telemetry.addLine(l);
            telemetry.update();
        }
        if (isStopRequested()) return;

        results.addAll(PreMatchCheck.lines(robot));

        step = "intake";
        results.add(motorCheck("intake", intakeMotor, robot.intake::setPower));
        step = "transfer";
        results.add(motorCheck("transfer", transferMotor, robot.transfer::setPower));
        step = "shooter";
        sounds.play(RobotSounds.SHOOT);
        results.add(shooterCheck());

        step = "gate";
        sounds.play(RobotSounds.GATE);
        robot.gate.setClosed(false);
        hold(WATCH_HOLD_S);
        robot.gate.setClosed(true);
        hold(WATCH_HOLD_S);
        results.add("WATCH gate: opened, then shut");

        step = "turret";
        sounds.play(RobotSounds.SERVO);
        for (double deg : new double[] {TURRET_SWING_DEG, -TURRET_SWING_DEG, 0.0}) {
            robot.turret.setAngleDeg(deg);
            hold(2 * TURRET_SWING_DEG / V2Constants.TURRET_SPEED_DEG_PER_S + WATCH_HOLD_S);
        }
        results.add(String.format(Locale.ROOT, "WATCH turret: %.0f deg left, %.0f deg right, forward",
                TURRET_SWING_DEG, TURRET_SWING_DEG));

        step = "flower bar";
        if (robot.flowerBar != null) {
            sounds.play(RobotSounds.SERVO);
            robot.flowerBar.setDown(true);
            hold(WATCH_HOLD_S);
            robot.flowerBar.setDown(false);
            hold(WATCH_HOLD_S);
            results.add("WATCH flower bar: down, then stowed");
        } else {
            results.add("!! flower bar: not in the config, skipped");
        }

        step = "lights";
        String[] names = {"red", "green", "blue", "purple", "white"};
        double[] colours = {V2Constants.LIGHT_RED, V2Constants.LIGHT_GREEN, V2Constants.LIGHT_BLUE,
                V2Constants.LIGHT_PURPLE, V2Constants.LIGHT_WHITE};
        for (int i = 0; i < colours.length && opModeIsActive(); i++) {
            step = "lights: " + names[i];
            lightLeft.setPosition(colours[i]);
            lightRight.setPosition(colours[i]);
            hold(WATCH_HOLD_S);
        }
        lightLeft.setPosition(V2Constants.LIGHT_OFF);
        lightRight.setPosition(V2Constants.LIGHT_OFF);
        results.add("WATCH lights: red, green, blue, purple, white (both sides)");

        robot.stop();
        step = "done";
        sounds.play(RobotSounds.POWER_DOWN);
        while (opModeIsActive()) {
            show();
        }
        robot.stop();
    }

    /** Runs one motor at full power for MOTOR_STEP_S; passes if its encoder saw it spin. */
    private String motorCheck(String name, DcMotorEx motor, java.util.function.DoubleConsumer power) {
        double fastest = 0.0;
        ElapsedTime t = new ElapsedTime();
        power.accept(1.0);
        while (opModeIsActive() && t.seconds() < MOTOR_STEP_S) {
            fastest = Math.max(fastest, Math.abs(motor.getVelocity()));
            idleLoop();
        }
        power.accept(0.0);
        hold(0.3);   // let it stop before the next motor, so one does not hide the other
        return fastest >= MIN_SPIN_TICKS_PER_S
                ? String.format(Locale.ROOT, "OK %s encoder: %.0f ticks/s", name, fastest)
                : String.format(Locale.ROOT, "!! %s encoder: %.0f ticks/s at full power "
                        + "(encoder cable unplugged, or the motor did not turn)", name, fastest);
    }

    /** Spins the shooter to CHECK_RPM for SHOOTER_STEP_S; passes if the encoder reads near it. */
    private String shooterCheck() {
        double matchTarget = robot.shooter.getTargetRpm();
        robot.shooter.setTargetRpm(CHECK_RPM);
        robot.shooter.setShooterOn(true);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < SHOOTER_STEP_S) {
            idleLoop();
        }
        double rpm = robot.shooter.measuredRpmNow();
        boolean fault = robot.shooter.encoderFault();
        robot.shooter.setShooterOn(false);
        robot.shooter.setTargetRpm(matchTarget);
        hold(0.5);
        if (fault) {
            return String.format(Locale.ROOT, "!! shooter encoder: %s (reads %.0f rpm)",
                    robot.shooter.encoderReversed() ? "reads BACKWARDS" : "silent while driven", rpm);
        }
        return rpm >= SHOOTER_PASS_FRACTION * CHECK_RPM
                ? String.format(Locale.ROOT, "OK shooter: %.0f rpm (asked %.0f)", rpm, CHECK_RPM)
                : String.format(Locale.ROOT, "!! shooter: %.0f rpm, asked %.0f", rpm, CHECK_RPM);
    }

    /** Keeps the shooter loop and the screen going for {@code seconds}. */
    private void hold(double seconds) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < seconds) {
            idleLoop();
        }
    }

    /** One loop: the shooter's velocity loop and the turret estimate (not the lights, they are ours). */
    private void idleLoop() {
        if (robot.pinpoint != null) robot.pinpoint.update();
        robot.shooter.update();
        robot.turret.update();
        show();
    }

    private void show() {
        int problems = 0;
        for (String r : results) if (r.startsWith("!!")) problems++;
        if (step.equals("done")) {
            telemetry.addLine(problems == 0 ? "SYSTEMS CHECK DONE: ALL OK (check the WATCH lines)"
                    : "SYSTEMS CHECK DONE: " + problems + " PROBLEM" + (problems == 1 ? "" : "S"));
        } else {
            telemetry.addLine("Checking: " + step);
        }
        for (String r : results) telemetry.addLine(r);
        telemetry.update();
    }
}
