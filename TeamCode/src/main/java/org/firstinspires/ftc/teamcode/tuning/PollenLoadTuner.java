package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.Locale;

/** Manual 0..4 pollen load calibration. No shooting, driving, or automatic threshold changes. */
@TeleOp(name = "V2 Pollen Load Tuner", group = "Tuning")
public class PollenLoadTuner extends LinearOpMode {
    // SET BY HAND (the team, 2026-12-10): settle after pressing A, then sample a three-second window.
    public static double SETTLE_S = 0.6;
    public static double SAMPLE_S = 3.0;
    public static double SAMPLE_INTERVAL_S = 0.1;
    public static String OUTPUT_DIR = "/sdcard/FIRST/pollen-calibration";
    private static final String TAG = "PollenLoadTuner";

    /** RPM from the configured motor encoder ratio; raw ticks/s remain the primary measurement. */
    private static double rpm(DcMotorEx motor, double ticksPerS) {
        double ticksPerRev = motor.getMotorType().getTicksPerRev();
        return ticksPerRev > 0 ? ticksPerS * 60.0 / ticksPerRev : Double.NaN; // SPEC: seconds/minute.
    }

    @Override public void runOpMode() {
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, V2Constants.INTAKE_NAME);
        DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, V2Constants.TRANSFER_NAME);
        DcMotor shooter = hardwareMap.get(DcMotor.class, V2Constants.SHOOTER_NAME);
        Servo gate = hardwareMap.get(Servo.class, V2Constants.GATE_NAME);
        intake.setPower(0); transfer.setPower(0); shooter.setPower(0);
        intake.setDirection(V2Constants.INTAKE_DIRECTION);
        transfer.setDirection(V2Constants.TRANSFER_DIRECTION);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        gate.setPosition(V2Constants.GATE_CLOSED);
        PollenLoadSamples[] saved = new PollenLoadSamples[V2Constants.HOPPER_CAPACITY + 1];
        PrintWriter csv = null;
        try {
            while (opModeInInit()) {
                telemetry.addLine("POLLEN LOAD TUNER: empty hopper first. Motors stay OFF until PLAY + A.");
                telemetry.addLine("After PLAY: press A to record 0. Then put in 1 pollen, press A; and so on to 4.");
                telemetry.addLine("A runs the intake and transfer for one capture and stops them by itself.");
                telemetry.addLine("B stops and cancels. Shooter OFF, gate CLOSED. dpad up/down overrides the load.");
                telemetry.addLine("A, B and the dpad work on either gamepad.");
                telemetry.update();
            }
            if (isStopRequested()) return;
            String fileName;
            try {
                File dir = new File(OUTPUT_DIR);
                if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create " + dir);
                File file = File.createTempFile("pollen-", ".csv", dir);
                csv = new PrintWriter(file, "UTF-8");
                fileName = file.getAbsolutePath();
                csv.println("capture,load,seconds,volts,intake_amps,transfer_amps,intake_ticks_s,transfer_ticks_s,intake_power,transfer_power,intake_rpm_configured,transfer_rpm_configured");
            } catch (IOException e) { fileName = "SAVE FAILED: " + e.getMessage() + " (take a photo)"; }
            ElapsedTime clock = new ElapsedTime();
            PollenLoadSamples capture = null;
            int label = 0, captureLabel = 0, captureId = 0, tried = 0;
            StringBuilder pending = new StringBuilder();
            double startedS = 0, nextSampleS = 0;
            // Either gamepad: a controller left on gamepad2 (or unassigned as gamepad1) must not look dead.
            boolean lastA = gamepad1.a || gamepad2.a;
            boolean lastUp = gamepad1.dpad_up || gamepad2.dpad_up, lastDown = gamepad1.dpad_down || gamepad2.dpad_down;
            String status = "Capture 0 EMPTY first, then confirm 1, 2, 3, 4 pollen.";
            while (opModeIsActive()) {
                double nowS = clock.seconds();
                boolean aNow = gamepad1.a || gamepad2.a, bNow = gamepad1.b || gamepad2.b;
                boolean upNow = gamepad1.dpad_up || gamepad2.dpad_up, downNow = gamepad1.dpad_down || gamepad2.dpad_down;
                if (aNow && !lastA) RobotLog.ii(TAG, "A pressed (gamepad1 %b, gamepad2 %b) at %.2f s, load %d, %s",
                        gamepad1.a, gamepad2.a, nowS, label, capture == null ? "idle" : "capture running");
                if (capture == null) {
                    if (upNow && !lastUp) label = Math.min(saved.length - 1, label + 1);
                    if (downNow && !lastDown) label = Math.max(0, label - 1);
                    if (aNow && !lastA) {
                        if (label != 0 && saved[0] == null) {
                            status = "Record the empty (0) baseline first.";
                            RobotLog.ii(TAG, "A ignored: load %d chosen before the empty baseline", label);
                        } else {
                            capture = new PollenLoadSamples(); captureLabel = label; tried = 0;
                            captureId++; pending.setLength(0);
                            startedS = nowS; nextSampleS = nowS + SETTLE_S;
                            status = "Running: settling, then sampling load " + label + ". B stops.";
                            RobotLog.ii(TAG, "capture %d started: load %d at %.2f s", captureId, label, nowS);
                        }
                    }
                }
                if (capture != null && bNow) {
                    RobotLog.ii(TAG, "capture %d cancelled by B at %.2f s", captureId, nowS);
                    capture = null; status = "Capture cancelled; previous result kept. Press A to retry.";
                }
                // SET BY HAND (the team, 2026-12-12): the motors run only during a capture, started by A
                // and stopped by the tuner itself when it ends (or by B), with no trigger to hold.
                boolean running = capture != null;
                intake.setPower(running ? IntakeController.INTAKE_POWER : 0);
                transfer.setPower(running ? V2Constants.TRANSFER_INTAKE_POWER : 0);
                if (capture != null && nowS >= nextSampleS && nowS < startedS + SETTLE_S + SAMPLE_S) {
                    nextSampleS = nowS + SAMPLE_INTERVAL_S;
                    double volts = Double.NaN;
                    for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                        double v = sensor.getVoltage();
                        if (Double.isFinite(v) && v > 0 && (!Double.isFinite(volts) || v < volts)) volts = v;
                    }
                    double ia = intake.getCurrent(CurrentUnit.AMPS), ta = transfer.getCurrent(CurrentUnit.AMPS);
                    double iv = intake.getVelocity(), tv = transfer.getVelocity();
                    tried++;
                    if (capture.add(volts, ia, ta, iv, tv)) {
                        pending.append(String.format(Locale.ROOT, "%d,%d,%.3f,%.3f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f%n",
                                captureId, captureLabel, nowS, volts, ia, ta, iv, tv, intake.getPower(), transfer.getPower(),
                                rpm(intake, iv), rpm(transfer, tv)));
                    }
                }
                if (capture != null && nowS >= startedS + SETTLE_S + SAMPLE_S) {
                    // SET BY HAND: require at least two seconds of valid samples, not one lucky reading.
                    if (capture.count() >= 20) {
                        // Flush now so each saved load is on disk even if the OpMode is killed.
                        String csvState = "no CSV";
                        if (csv != null) {
                            csv.print(pending); csv.flush();
                            csvState = csv.checkError() ? "CSV WRITE FAILED" : "CSV ok";
                            if (csv.checkError()) fileName = "CSV WRITE FAILED (take a photo)";
                        }
                        saved[captureLabel] = capture;
                        // A new empty baseline invalidates the old loaded measurements.
                        if (captureLabel == 0) for (int i = 1; i < saved.length; i++) saved[i] = null;
                        // SET BY HAND (the team, 2026-12-12): move to the lowest load not yet recorded by
                        // itself, so the normal run is 0 -> 1 -> ... -> 4 and a dpad skip is not lost.
                        int next = -1;
                        for (int i = 0; i < saved.length && next < 0; i++) if (saved[i] == null) next = i;
                        if (next >= 0) {
                            label = next;
                            status = "Saved " + captureLabel + " pollen. Motors stopped. Put in pollen to make "
                                    + label + ", then press A.";
                        } else {
                            status = "Saved " + captureLabel + " pollen. All 0.." + (saved.length - 1)
                                    + " recorded; repeat at another battery charge.";
                        }
                        RobotLog.ii(TAG, "capture %d saved: load %d, %d of %d samples valid, %s; next load %d",
                                captureId, captureLabel, capture.count(), tried, csvState, label);
                    } else {
                        status = "Too few valid samples (" + capture.count() + " of " + tried
                                + "): check sensors; press A to retry.";
                        RobotLog.ii(TAG, "capture %d FAILED: load %d, only %d of %d samples valid",
                                captureId, captureLabel, capture.count(), tried);
                    }
                    capture = null;
                    if (csv != null && csv.checkError()) fileName = "CSV WRITE FAILED (take a photo)";
                }
                telemetry.addData("Status", status);
                telemetry.addData("A button (either gamepad)", aNow ? "PRESSED" : "not pressed");
                telemetry.addData("Pollen in hopper now (auto; dpad overrides)", label);
                telemetry.addData("Intake / transfer", running ? "RUNNING -- B stops" : "OFF");
                if (capture != null) telemetry.addData("Capture", "%.1f / %.1f s, n=%d",
                        nowS - startedS, SETTLE_S + SAMPLE_S, capture.count());
                for (int i = 0; i < saved.length; i++) {
                    telemetry.addData(i + " pollen", saved[i] == null ? "not recorded" : saved[i].summary());
                    if (saved[i] != null) telemetry.addData(i + " ranges", saved[i].ranges());
                }
                telemetry.addData("RPM (configured motor)", "intake %.0f / transfer %.0f",
                        rpm(intake, intake.getVelocity()), rpm(transfer, transfer.getVelocity()));
                telemetry.addData("Encoder ticks/rev (config)", "intake %.1f / transfer %.1f",
                        intake.getMotorType().getTicksPerRev(), transfer.getMotorType().getTicksPerRev());
                telemetry.addData("CSV", fileName);
                telemetry.addLine("I=intake, T=transfer; rows use ticks/s. RPM uses the motor configuration above.");
                telemetry.addLine("No thresholds applied. Repeat the full 0..4 series at another battery charge.");
                telemetry.update();
                lastA = aNow; lastUp = upNow; lastDown = downNow;
                idle();
            }
        } finally {
            intake.setPower(0); transfer.setPower(0); shooter.setPower(0);
            gate.setPosition(V2Constants.GATE_CLOSED);
            if (csv != null) csv.close();
        }
    }
}
