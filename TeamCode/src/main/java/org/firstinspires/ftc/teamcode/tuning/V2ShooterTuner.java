package org.firstinspires.ftc.teamcode.tuning;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.panels.PanelsPages;
import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.SecondShooterMotor;
import org.firstinspires.ftc.teamcode.subsystems.ShooterController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.tuning.shooter.FlywheelMetrics;
import org.firstinspires.ftc.teamcode.tuning.shooter.FlywheelTunerCore;
import org.firstinspires.ftc.teamcode.tuning.shooter.TunerSettings;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * V2 Shooter Tuner: tunes and tests the V2 robot's one shooter (`shooter`). ROBOT ON BLOCKS, NO
 * POLLEN. Everything is on gamepad1 and on the Driver Station:
 *   PLAY         starts the full automatic tune BY ITSELF (every setting, at every
 *                TunerSettings.SETPOINTS_RPM, and bang-bang), under 2 minutes, through to the PASS/FAIL
 *                table and the paste-ready block with no input; progress and an ETA on screen
 *   A            runs it again; on PASS the result is applied live to
 *                MechanismConstants.V2_SHOOTER (V2 TeleOp uses it until the app restarts; NOT
 *                saved until the printed block is pasted into MechanismConstants)
 *   dpad up/down pick a setpoint;  X  spin to it and hold it with the current settings
 *   Y            a simulated shot (the power cut for 0.15 s), and its recovery time
 *   bumpers      pick a setting;  dpad left/right  nudge it (gains by 10 %, alphas by 0.05, ...)
 *   B            stop the flywheel, or abort a running tune
 *   back         print the paste-ready block for the current settings
 * STOP always cuts the power. Target, measured speed and power also go to Panels for graphs, and
 * every loop to the log (Tuner/*).
 */
@TeleOp(name = "V2 Shooter Tuner", group = "Tuning")
public class V2ShooterTuner extends LinearOpMode {

    /** The blackboard key this OpMode posts its state under (idle, holding, tuning, PASS, FAIL,
     *  aborted): for the sim test. */
    public static final String STATE_KEY = "V2ShooterTuner.state";
    /** The last tune's report and result lines, joined by newlines (for the sim test). */
    public static final String REPORT_KEY = "V2ShooterTuner.report";

    private final ElapsedTime clock = new ElapsedTime();
    private VoltageSensor battery;
    private FlywheelTunerCore core;
    private TelemetryManager panels;

    private int setpointIdx;
    private int settingIdx = 0;
    private boolean holding = false;
    private boolean tuning = false;
    private boolean abortRequested = false;
    private double shotEndS = Double.NaN;
    private double lastRecoveryS = Double.NaN;
    private List<String> lastLines = new ArrayList<>();
    private String handNote = "";

    // Edge detection.
    private boolean pA, pB, pX, pY, pUp, pDown, pLeft, pRight, pLb, pRb, pBack;

    private static final String[] SETTINGS = {"kP", "kI", "kD", "kF", "kS", "rpmFilterAlpha",
            "derivativeAlpha", "powerSmoothingAlpha", "integralLimit", "rpmTolerance", "bangBangRpm"};

    /** The shooter's two motors on the wheel; second is null with V2Constants.SHOOTER_TWO_MOTORS off. */
    private DcMotorEx first;
    private SecondShooterMotor second;
    private double secondUpdateS = 0.0;
    private String motors = "";

    @Override
    public void runOpMode() {
        PanelsPages.sync();
        try {
            battery = hardwareMap.voltageSensor.iterator().next();
        } catch (Exception ignored) {
        }
        try {
            panels = PanelsTelemetry.INSTANCE.getTelemetry();
        } catch (Throwable t) {
            panels = null;   // not on a robot (the sim): no Panels
        }
        DcMotorEx motor = (DcMotorEx) hardwareMap.get(DcMotor.class, V2Constants.SHOOTER_NAME);
        motor.setDirection(V2Constants.SHOOTER_DIRECTION);
        first = motor;
        second = SecondShooterMotor.fromConfig(hardwareMap, motor);
        motors = motorsLine();
        ShooterController.Config work = FlywheelTunerCore.copy(MechanismConstants.V2_SHOOTER);
        work.label = "V2 (tuner)";
        work.allowReverse = false;   // the no-reverse clamp, always
        Host host = new Host();
        core = new FlywheelTunerCore(motor, work, host, "V2_SHOOTER");
        setpointIdx = indexOf(TunerSettings.TUNE_TARGET_RPM);
        post("idle");

        telemetry.setAutoClear(true);
        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("V2 SHOOTER TUNER: robot on blocks, NO POLLEN.");
            telemetry.addLine(motors);
            telemetry.addLine("PLAY starts the full tune by itself (500 idle, 3120 shooting), under 2 min; B aborts.");
            controls();
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return;
        clock.reset();
        RlogTelemetry.start("V2ShooterTuner", clock::seconds);
        RlogTelemetry.beginLoop();
        try {
            // The full tune starts by itself at PLAY (the team, 2026-12-12: "automatically do the
            // following all by itself: 50, 100, 500, 1000, 2000, 3100"); A re-runs it.
            pA = gamepad1.a;
            runAutoTune();
            while (opModeIsActive()) {
                buttons();
                if (holding) core.hold(TunerSettings.SETPOINTS_RPM[setpointIdx]);
                core.step();   // runs host.loop(): telemetry, log, idle
            }
        } finally {
            motor.setPower(0.0);   // STOP always cuts the power
            if (second != null) second.stop();
            RlogTelemetry.stop();
        }
    }

    // ------------------------------------------------------------------ host

    private final class Host implements FlywheelTunerCore.Host {
        @Override
        public boolean keepGoing() {
            return opModeIsActive() && !abortRequested;
        }

        @Override
        public void loop(FlywheelTunerCore c) {
            if (second != null) {   // copies whatever the tuner just gave the first motor
                double now = clock.seconds();
                second.update(first.getPower(), Math.max(0.0, now - secondUpdateS));
                secondUpdateS = now;
                if (second.fault()) {
                    abortRequested = true;
                    telemetry.addLine("shooter2 FIGHTS shooter: check V2Constants.SHOOTER_2_DIRECTION");
                }
            }
            if (tuning && gamepad1.b && !pB) abortRequested = true;
            if (tuning) pB = gamepad1.b;
            show();
            RlogTelemetry.endLoop();
            RlogTelemetry.beginLoop();
            idle();
        }

        @Override
        public double seconds() {
            return clock.seconds();
        }

        @Override
        public double volts() {
            try {
                if (battery != null) {
                    double v = battery.getVoltage();
                    if (v > 1) return v;
                }
            } catch (Exception ignored) {
            }
            return 12.0;
        }
    }

    // ------------------------------------------------------------------ buttons

    private void buttons() {
        boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        boolean lb = gamepad1.left_bumper, rb = gamepad1.right_bumper, back = gamepad1.back;
        double n = TunerSettings.SETPOINTS_RPM.length;
        if (up && !pUp) setpointIdx = (int) Math.min(n - 1, setpointIdx + 1);
        if (down && !pDown) setpointIdx = Math.max(0, setpointIdx - 1);
        if (rb && !pRb) settingIdx = (settingIdx + 1) % SETTINGS.length;
        if (lb && !pLb) settingIdx = (settingIdx + SETTINGS.length - 1) % SETTINGS.length;
        if (right && !pRight) nudge(+1);
        if (left && !pLeft) nudge(-1);
        if (x && !pX) {
            holding = true;
            post("holding");
        }
        if (b && !pB) {
            holding = false;
            core.stop();
            post("idle");
        }
        if (y && !pY && holding) {
            core.fireShot(TunerSettings.SHOT_CUT_S);
            shotEndS = clock.seconds() + TunerSettings.SHOT_CUT_S;
            lastRecoveryS = Double.NaN;
        }
        if (back && !pBack) {
            lastLines = core.currentBlock(dateLabel());
            for (String l : lastLines) RobotLog.ii("V2ShooterTuner", l);
        }
        boolean startTune = a && !pA;
        pA = a; pB = b; pX = x; pY = y; pUp = up; pDown = down; pLeft = left; pRight = right;
        pLb = lb; pRb = rb; pBack = back;
        if (startTune) runAutoTune();
    }

    private void runAutoTune() {
        holding = false;
        tuning = true;
        abortRequested = false;
        pB = gamepad1.b;
        post("tuning");
        FlywheelTunerCore.Result r = core.autoTune(dateLabel());
        tuning = false;
        List<String> lines = new ArrayList<>();
        if (r.aborted) {
            lines.add("ABORTED: nothing applied.");
            post("aborted");
        } else {
            lines.add("RESULT: " + (r.pass ? "PASS" : "FAIL: " + r.failure));
            lines.addAll(FlywheelTunerCore.table(r));
            if (r.pass) {
                FlywheelTunerCore.apply(core.config(), MechanismConstants.V2_SHOOTER);
                lines.add("APPLIED LIVE to MechanismConstants.V2_SHOOTER: V2 TeleOp uses it until the app restarts.");
                lines.add("NOT SAVED until this block is pasted into MechanismConstants:");
            } else {
                lines.add("NOT APPLIED. The tuner's own settings are back to the robot's.");
            }
            lines.addAll(r.paste);
            post(r.pass ? "PASS" : "FAIL");
        }
        if (!r.pass) FlywheelTunerCore.apply(MechanismConstants.V2_SHOOTER, core.config());
        for (String l : r.report) RobotLog.ii("V2ShooterTuner", l);
        for (String l : lines) RobotLog.ii("V2ShooterTuner", l);
        RlogTelemetry.record("Tuner/result", String.join("\n", lines));
        lastLines = lines;
        List<String> all = new ArrayList<>(r.report);
        all.addAll(lines);
        OpMode.blackboard.put(REPORT_KEY, String.join("\n", all));
    }

    // ------------------------------------------------------------------ settings

    private void nudge(int dir) {
        ShooterController.Config c = core.config();
        String name = SETTINGS[settingIdx];
        double v = get(c, name);
        double nv;
        switch (name) {
            case "kP": case "kI": case "kD":
                nv = v == 0.0 ? (dir > 0 ? smallest(name) : 0.0) : v * (dir > 0 ? 1.1 : 1.0 / 1.1);
                c.gainScheduleRpm = null;   // a hand edit uses the plain gains at every speed
                handNote = "gain schedule OFF: hand-edited plain gains at every speed";
                break;
            case "kF": nv = v + 0.01 * dir; break;
            case "kS": nv = Math.max(0.0, v + 0.005 * dir); break;
            case "integralLimit": nv = Math.max(0.0, v + 10.0 * dir); break;
            case "bangBangRpm": nv = Math.max(0.0, v + 25.0 * dir); break;
            case "rpmTolerance": nv = Math.max(5.0, v + 5.0 * dir); break;
            default: nv = Math.max(0.05, Math.min(1.0, v + 0.05 * dir)); break;   // the alphas
        }
        set(c, name, nv);
    }

    private static double smallest(String name) {
        // A first step from 0: about loop gain 0.25 for kP, and kD / kI of the same family.
        switch (name) {
            case "kP": return 0.00005;
            case "kD": return 0.0000005;
            default: return 0.00002;
        }
    }

    private static double get(ShooterController.Config c, String n) {
        switch (n) {
            case "kP": return c.kP;
            case "kI": return c.kI;
            case "kD": return c.kD;
            case "kF": return c.kF;
            case "kS": return c.kS;
            case "rpmFilterAlpha": return c.rpmFilterAlpha;
            case "derivativeAlpha": return c.derivativeAlpha;
            case "powerSmoothingAlpha": return c.powerSmoothingAlpha;
            case "integralLimit": return c.integralLimit;
            case "bangBangRpm": return c.bangBangRpm;
            default: return c.rpmTolerance;
        }
    }

    private static void set(ShooterController.Config c, String n, double v) {
        switch (n) {
            case "kP": c.kP = v; break;
            case "kI": c.kI = v; break;
            case "kD": c.kD = v; break;
            case "kF": c.kF = v; break;
            case "kS": c.kS = v; break;
            case "rpmFilterAlpha": c.rpmFilterAlpha = v; break;
            case "derivativeAlpha": c.derivativeAlpha = v; break;
            case "powerSmoothingAlpha": c.powerSmoothingAlpha = v; break;
            case "integralLimit": c.integralLimit = v; break;
            case "bangBangRpm": c.bangBangRpm = v; break;
            default: c.rpmTolerance = v; break;
        }
    }

    // ------------------------------------------------------------------ telemetry

    private void show() {
        double now = clock.seconds();
        ShooterController ctl = core.controller();
        double sp = TunerSettings.SETPOINTS_RPM[setpointIdx];
        double window = TunerSettings.WINDOW_RPM[Math.min(setpointIdx, TunerSettings.WINDOW_RPM.length - 1)];
        double score = core.scoreRpm();
        if (!Double.isNaN(shotEndS) && now >= shotEndS && Double.isNaN(lastRecoveryS)
                && Math.abs(score - ctl.getTargetRpm()) <= window) {
            lastRecoveryS = now - shotEndS;
        }
        if (tuning) {
            telemetry.addLine("AUTO-TUNING (every speed, by itself): " + core.phase()
                    + (core.detail().isEmpty() ? "" : " (" + core.detail() + ")"));
            double eta = core.etaS();
            telemetry.addData("Progress", "%.0f %%, about %s left", 100 * core.progress(),
                    Double.isNaN(eta) ? "?" : String.format(Locale.ROOT, "%d:%02d", (int) eta / 60, (int) eta % 60));
            telemetry.addLine(motors);
            telemetry.addLine("B = abort");
        } else {
            controls();
            telemetry.addData("Setpoint", "%.0f rpm %s", sp, holding ? "(HOLDING)" : "(X to spin)");
        }
        telemetry.addData("Speed", "%.0f / %.0f rpm (scored %.0f)", ctl.getCurrentRpm(), ctl.getTargetRpm(), score);
        telemetry.addData("Power", "%.2f", ctl.getLastAppliedPower());
        telemetry.addData("Battery", "%.2f V", new Host().volts());
        if (holding) {
            FlywheelMetrics.Hold h = core.liveHold(2.0, window);
            telemetry.addData("Last 2 s", "mean error %+.1f, ripple p2p %.0f rpm, %.0f %% in +-%.0f",
                    h.meanErrorRpm, h.peakToPeakRpm, 100 * h.inWindow, window);
            telemetry.addData("Shot recovery", Double.isNaN(lastRecoveryS) ? "-" : String.format(Locale.ROOT, "%.2f s", lastRecoveryS));
        }
        ShooterController.Config c = core.config();
        telemetry.addData("Editing", "%s = %.7f (bumpers pick, dpad left/right nudge)", SETTINGS[settingIdx], get(c, SETTINGS[settingIdx]));
        telemetry.addData("Gains", "kP %.6f kI %.7f kD %.7f kF %.2f kS %.4f bang-bang %.0f rpm%s", c.kP, c.kI, c.kD, c.kF, c.kS, c.bangBangRpm,
                c.gainScheduleRpm == null ? "" : " (scheduled by speed)");
        if (!handNote.isEmpty()) telemetry.addLine(handNote);
        for (String l : lastLines) telemetry.addLine(l);
        telemetry.update();
        if (panels != null) {
            try {
                panels.addData("targetRpm", ctl.getTargetRpm());
                panels.addData("measuredRpm", ctl.getCurrentRpm());
                panels.addData("scoredRpm", score);
                panels.addData("power", ctl.getLastAppliedPower());
                panels.update();
            } catch (Throwable t) {
                panels = null;
            }
        }
    }

    /** One motor or two: the gains only fit the number they were tuned with. */
    private String motorsLine() {
        if (second != null) return "Tuning BOTH motors (shooter + shooter2)";
        return hardwareMap.tryGet(DcMotorEx.class, V2Constants.SHOOTER_2_NAME) == null ? "Tuning ONE motor (shooter)"
                : "Tuning ONE motor, but shooter2 is in the configuration: for both, turn on twoMotors in Panels"
                + " (Shooter page), then INIT again";
    }

    private void controls() {
        telemetry.addLine("A full auto-tune | X hold | Y shot | B stop/abort | dpad up/down speed | "
                + "bumpers setting, dpad left/right nudge | back print block");
    }

    // ------------------------------------------------------------------ helpers

    private void post(String state) {
        OpMode.blackboard.put(STATE_KEY, state);
    }

    private static int indexOf(double rpm) {
        double[] s = TunerSettings.SETPOINTS_RPM;
        int best = 0;
        for (int i = 0; i < s.length; i++) if (Math.abs(s[i] - rpm) < Math.abs(s[best] - rpm)) best = i;
        return best;
    }

    /** Text only (the paste block's label): the robot's date. */
    private static String dateLabel() {
        return new SimpleDateFormat("yyyy-MM-dd", Locale.ROOT).format(new Date());
    }
}
