package org.firstinspires.ftc.teamcode.tuning.shooter;

import static org.firstinspires.ftc.teamcode.tuning.shooter.TunerSettings.at;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.subsystems.ShooterController;
import org.firstinspires.ftc.teamcode.tuning.ShooterTuning;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The shooter tuner: measures one flywheel and tunes every ShooterController setting for it at
 * each of TunerSettings.SETPOINTS_RPM, then verifies the result. Hardware-agnostic apart from
 * the motor: the OpMode is a {@link Host} that runs once per loop (telemetry, the log, the
 * gamepad), so the automatic tune and the manual mode share this one controller and one motor.
 *
 * The automatic tune, in order (every number it chooses is reported with what chose it):
 *   1. Battery check (TunerSettings.MIN_BATTERY_V).
 *   2. Feedforward: open-loop sweep, each point held until its mean speed settles; a least-squares
 *      line of (power x volts / 12) against speed gives the top speed at 12 V and kS. A poor fit
 *      (r squared under FIT_MIN_R2) stops the tune.
 *   3. Filters at TUNE_TARGET_RPM with a gentle provisional kP: rpmFilterAlpha, then
 *      powerSmoothingAlpha, the least smoothing unless more cuts the ripple enough.
 *   4. Per setpoint: kP over a grid of loop gains, scored by the real use (a step in from 500, or
 *      from half the setpoint, plus a shot at the shot setpoints), hard rejects for overshoot,
 *      ripple and oscillation; the best backed off by KP_MARGIN. Then kD if it cuts the ripple,
 *      derivativeAlpha with it at the main target, then kI only if a mean error is left.
 *   5. The gains become a schedule by target rpm (ShooterController.Config.gainSchedule*); the
 *      main target's are also the plain kP / kI / kD. rpmTolerance from the measured ripple.
 *   6. Verification, VERIFY_REPEATS times: each setpoint held HOLD_S, shots at the shot setpoints,
 *      a burst at the main target. Every one must pass, or the result is FAIL.
 *
 * Speed for scoring is the encoder position change over a window (TunerSettings.SCORE_WINDOW_*),
 * not the hub's velocity, which moves in steps of about 43 rpm on a 28-tick encoder.
 */
public final class FlywheelTunerCore {

    /** The OpMode side. */
    public interface Host {
        /** False to stop: STOP pressed, or the driver aborted. */
        boolean keepGoing();

        /** Once per control loop, after the motor is written: telemetry, the log, the gamepad,
         *  then yield the loop (LinearOpMode.idle()). */
        void loop(FlywheelTunerCore core);

        /** A steady clock, seconds. */
        double seconds();

        /** Battery voltage now. */
        double volts();
    }

    /** Thrown inside a tune when the host says stop. */
    static final class Aborted extends RuntimeException {
        Aborted() {
            super("aborted");
        }
    }

    /** What one setpoint ended up with. */
    public static final class SetpointResult {
        public double rpm;
        public double kP, kI, kD;
        public String chosenBy = "";
        public boolean failed;
        public String failure = "";
    }

    /** One verification of one setpoint. */
    public static final class Check {
        public double rpm;
        public int run;
        public FlywheelMetrics.Hold hold;
        public double settleS = Double.NaN;
        public double recoveryS = Double.NaN;
        public double burstMinRpm = Double.NaN;
        public double burstRecoveryS = Double.NaN;
        public boolean pass;
        public String missed = "";
    }

    /** The whole tune. */
    public static final class Result {
        public boolean pass;
        public boolean aborted;
        public String failure = "";
        public double startVolts;
        public ShooterTuning.Feedforward ff;
        public double fitRmsTps;
        public final List<SetpointResult> setpoints = new ArrayList<>();
        public final List<Check> checks = new ArrayList<>();
        public final List<String> report = new ArrayList<>();
        public final List<String> paste = new ArrayList<>();
    }

    private final DcMotorEx motor;
    private final ShooterController.Config cfg;
    private final ShooterController controller;
    private final Host host;
    private final String field;

    private String phase = "idle";

    // Progress through a tune, in expected seconds per stage. SET FROM SIM (2026-12-12, the 478 s
    // sim tune): the sweep about 15 s, the two filters about 35 s, each speed's search about 55 s,
    // each verification check about 8 s. The ETA scales the rest by the pace so far.
    static final double SWEEP_WEIGHT_S = 15.0;
    static final double FILTERS_WEIGHT_S = 35.0;
    static final double SETPOINT_WEIGHT_S = 55.0;
    static final double CHECK_WEIGHT_S = 8.0;
    private double progressDone = 0.0;
    private double progressTotal = 1.0;
    private double tuneStartS = Double.NaN;
    private boolean tuneRunning = false;
    private String detail = "";
    private boolean openLoop = false;
    private double openPower = 0.0;
    private double cutUntilS = -1.0;
    private boolean wantOn = false;

    // Encoder position history: (seconds, ticks), a ring.
    private static final int HIST = 1024;
    private final double[] histT = new double[HIST];
    private final double[] histPos = new double[HIST];
    private final double[] histVel = new double[HIST];     // the hub's own velocity, ticks/s
    private final double[] histScore = new double[HIST];   // scoreRpm() at each sample
    private int histStart = 0;
    private int histCount = 0;

    // The loop's samples while a trial records (seconds, score rpm, power).
    private Samples recording = null;

    /**
     * @param motor the shooter motor, direction already set
     * @param cfg   the working settings: this core changes them as it tunes (a copy, not the
     *              robot's own Config)
     * @param field the Java name to paste into, e.g. "V2_SHOOTER"
     */
    public FlywheelTunerCore(DcMotorEx motor, ShooterController.Config cfg, Host host, String field) {
        this.motor = motor;
        this.cfg = cfg;
        this.host = host;
        this.field = field;
        this.controller = new ShooterController(cfg, motor, null, null);
        controller.setVoltageSource(host::volts);
    }

    public ShooterController controller() {
        return controller;
    }

    public ShooterController.Config config() {
        return cfg;
    }

    public String phase() {
        return phase;
    }

    public String detail() {
        return detail;
    }

    /** Share of the running (or last) tune done, 0..1. */
    public double progress() {
        return Math.max(0.0, Math.min(1.0, progressDone / progressTotal));
    }

    /** Seconds left in the running tune, estimated (NaN when none runs). */
    public double etaS() {
        if (!tuneRunning) return Double.NaN;
        double elapsed = host.seconds() - tuneStartS;
        double rest = progressTotal - progressDone;
        return progressDone > 0 ? elapsed / progressDone * rest : rest;
    }

    private void done(double weightS) {
        progressDone += weightS;
    }

    /** True while a trial or check is recording samples (for tests). */
    boolean isRecording() {
        return recording != null;
    }

    // ------------------------------------------------------------------ the loop

    /** One control loop: write the motor, record the encoder, let the host run. */
    public void step() {
        double now = host.seconds();
        if (openLoop) {
            motor.setPower(openPower);
        } else {
            controller.setShooterOn(wantOn && now >= cutUntilS);
            controller.update();
        }
        record(now, motor.getCurrentPosition(), motor.getVelocity());
        double score = scoreRpm();
        histScore[(histStart + histCount - 1) % HIST] = score;
        if (recording != null) {
            recording.add(now, score, openLoop ? openPower : controller.getLastAppliedPower());
        }
        RlogTelemetry.record("Tuner/targetRpm", openLoop ? Double.NaN : controller.getTargetRpm());
        RlogTelemetry.record("Tuner/measuredRpm", controller.getCurrentRpm());
        RlogTelemetry.record("Tuner/scoreRpm", score);
        RlogTelemetry.record("Tuner/power", openLoop ? openPower : controller.getLastAppliedPower());
        RlogTelemetry.record("Tuner/volts", host.volts());
        RlogTelemetry.record("Tuner/phase", phase + (detail.isEmpty() ? "" : ": " + detail));
        RlogTelemetry.record("Tuner/kP", cfg.kP);
        RlogTelemetry.record("Tuner/kI", cfg.kI);
        RlogTelemetry.record("Tuner/kD", cfg.kD);
        host.loop(this);
    }

    /** Closed loop at {@code rpm} with the working settings (manual mode, and every trial). */
    public void hold(double rpm) {
        openLoop = false;
        wantOn = rpm > 0;
        controller.setTargetRpm(rpm);
    }

    /** A shot: the power cut for {@code seconds} from now. */
    public void fireShot(double seconds) {
        cutUntilS = host.seconds() + seconds;
    }

    /** Power off: open loop at 0 (the flywheel coasts). */
    public void stop() {
        wantOn = false;
        openLoop = true;
        openPower = 0.0;
        motor.setPower(0.0);
        // The controller's last written power is stale now: run it off so it writes a real 0.
        controller.setShooterOn(false);
        controller.update();
        motor.setPower(0.0);
    }

    /**
     * Speed for scoring, rpm. Below WINDOW_SLOW_BELOW_RPM: the encoder position change over
     * SCORE_WINDOW_SLOW_S (fine counts at low speed; a read a few ms off is a small share of the
     * long window). From there up: the mean of the hub's own velocity over SCORE_WINDOW_S. The hub
     * times its velocity itself, so it is free of the few ms by which a read lands off the loop's
     * clock: on the robot (2026-12-12) that alone swung the position speed +-150 rpm at a steady
     * 3100 and failed every speed from 1000 up. Its 43 rpm steps dither and average out.
     */
    public double scoreRpm() {
        double target = openLoop ? Double.MAX_VALUE : controller.getTargetRpm();
        if (target < TunerSettings.WINDOW_SLOW_BELOW_RPM) {
            return ticksPerSecondOver(TunerSettings.SCORE_WINDOW_SLOW_S) * 60.0 / cfg.ticksPerRev;
        }
        return hubTicksPerSecondOver(TunerSettings.SCORE_WINDOW_S) * 60.0 / cfg.ticksPerRev;
    }

    /** Mean of the hub's velocity over the last {@code window} seconds, ticks/s. */
    private double hubTicksPerSecondOver(double window) {
        if (histCount < 1) return 0.0;
        int last = (histStart + histCount - 1) % HIST;
        double now = histT[last];
        double sum = 0.0;
        int n = 0;
        for (int k = histCount - 1; k >= 0; k--) {
            int idx = (histStart + k) % HIST;
            if (now - histT[idx] > window) break;
            sum += histVel[idx];
            n++;
        }
        return sum / n;
    }

    private void record(double t, double ticks, double ticksPerSecond) {
        int idx;
        if (histCount == HIST) {
            histStart = (histStart + 1) % HIST;
            idx = (histStart + HIST - 1) % HIST;
        } else {
            idx = (histStart + histCount) % HIST;
            histCount++;
        }
        histT[idx] = t;
        histPos[idx] = ticks;
        histVel[idx] = ticksPerSecond;
        histScore[idx] = 0.0;
    }

    /** Mean speed over the last {@code window} seconds, ticks/s (0 before there is any history). */
    private double ticksPerSecondOver(double window) {
        return ticksPerSecondBetween(window, 0.0);
    }

    /** Mean speed over [now - older, now - newer], ticks/s. */
    private double ticksPerSecondBetween(double older, double newer) {
        if (histCount < 2) return 0.0;
        int last = (histStart + histCount - 1) % HIST;
        double now = histT[last];
        int a = -1, b = -1;
        for (int k = histCount - 1; k >= 0; k--) {
            int idx = (histStart + k) % HIST;
            double age = now - histT[idx];
            if (b < 0 && age >= newer) b = idx;
            if (age >= older) {
                a = idx;
                break;
            }
        }
        if (a < 0) a = histStart;
        if (b < 0 || a == b) return 0.0;
        double span = histT[b] - histT[a];
        return span > 0 ? (histPos[b] - histPos[a]) / span : 0.0;
    }

    /** Runs the loop for {@code seconds}, stopping the tune if the host says so. */
    private void runFor(double seconds) {
        double end = host.seconds() + seconds;
        while (host.seconds() < end) {
            if (!host.keepGoing()) throw new Aborted();
            step();
        }
    }

    // ------------------------------------------------------------------ the automatic tune

    /** Runs the whole tune. The working Config ends holding the result (pass or fail). */
    public Result autoTune(String dateLabel) {
        Result r = new Result();
        int n = TunerSettings.SETPOINTS_RPM.length;
        progressTotal = SWEEP_WEIGHT_S + FILTERS_WEIGHT_S + n * SETPOINT_WEIGHT_S
                + TunerSettings.VERIFY_REPEATS * n * CHECK_WEIGHT_S;
        progressDone = 0.0;
        tuneStartS = host.seconds();
        tuneRunning = true;
        try {
            tune(r, dateLabel);
        } catch (Aborted a) {
            r.aborted = true;
            r.pass = false;
            r.failure = "aborted (B or STOP) during " + phase;
            r.report.add("ABORTED during " + phase + ": nothing applied.");
        } finally {
            tuneRunning = false;
            if (r.pass || !r.aborted) progressDone = progressTotal;
            recording = null;   // an abort mid-trial must not leave manual mode recording forever
            cutUntilS = -1.0;
            stop();
            phase = r.aborted ? "aborted" : r.pass ? "done: PASS" : "done: FAIL";
            detail = "";
        }
        return r;
    }

    private void tune(Result r, String dateLabel) {
        // 1. Battery.
        phase = "battery";
        r.startVolts = host.volts();
        if (r.startVolts < TunerSettings.MIN_BATTERY_V) {
            r.failure = String.format(Locale.ROOT, "battery %.2f V is under %.2f V: charge it (sag skews the feedforward)",
                    r.startVolts, TunerSettings.MIN_BATTERY_V);
            r.report.add("FAIL: " + r.failure);
            return;
        }

        // 2. Feedforward.
        if (!sweep(r)) return;
        done(SWEEP_WEIGHT_S);
        double maxRpm = cfg.ffReferenceMaxTicksPerSec * 60.0 / cfg.ticksPerRev;

        // 3. Filters at the main target, with a gentle provisional kP.
        cfg.gainScheduleRpm = null;
        cfg.kI = 0.0;
        cfg.kD = 0.0;
        cfg.kP = 1.0 / maxRpm;
        int mainIdx = mainIndex();
        double main = TunerSettings.SETPOINTS_RPM[mainIdx];
        cfg.rpmFilterAlpha = pickFilter(r, "rpmFilterAlpha", TunerSettings.RPM_FILTER_ALPHAS, mainIdx, Filter.RPM);
        cfg.powerSmoothingAlpha = pickFilter(r, "powerSmoothingAlpha", TunerSettings.POWER_SMOOTHING_ALPHAS, mainIdx, Filter.POWER);
        done(FILTERS_WEIGHT_S);

        // 4. Gains per setpoint.
        double maxKi = 0.0;
        for (int i = 0; i < TunerSettings.SETPOINTS_RPM.length; i++) {
            SetpointResult sp = tuneSetpoint(r, i, maxRpm);
            done(SETPOINT_WEIGHT_S);
            r.setpoints.add(sp);
            maxKi = Math.max(maxKi, sp.kI);
        }
        for (SetpointResult sp : r.setpoints) {
            if (sp.failed) {
                r.failure = String.format(Locale.ROOT, "no kP held %.0f rpm (%s)", sp.rpm, sp.failure);
                r.report.add("FAIL: " + r.failure);
                return;
            }
        }

        // 5. The schedule, the plain gains, the integral limit, the at-target window.
        int n = r.setpoints.size();
        cfg.gainScheduleRpm = new double[n];
        cfg.gainScheduleKp = new double[n];
        cfg.gainScheduleKi = new double[n];
        cfg.gainScheduleKd = new double[n];
        for (int i = 0; i < n; i++) {
            SetpointResult sp = r.setpoints.get(i);
            cfg.gainScheduleRpm[i] = sp.rpm;
            cfg.gainScheduleKp[i] = sp.kP;
            cfg.gainScheduleKi[i] = sp.kI;
            cfg.gainScheduleKd[i] = sp.kD;
        }
        SetpointResult m = r.setpoints.get(mainIdx);
        cfg.kP = m.kP;
        cfg.kI = m.kI;
        cfg.kD = m.kD;
        if (maxKi > 0) {
            cfg.integralLimit = TunerSettings.INTEGRAL_MAX_POWER / maxKi;
            r.report.add(String.format(Locale.ROOT, "integralLimit %.1f rpm*s: the biggest kI (%.6f) x it = %.2f power at most",
                    cfg.integralLimit, maxKi, TunerSettings.INTEGRAL_MAX_POWER));
        }

        // 6. Verification.
        phase = "verify";
        boolean all = true;
        for (int run = 1; run <= TunerSettings.VERIFY_REPEATS; run++) {
            for (int i = 0; i < TunerSettings.SETPOINTS_RPM.length; i++) {
                Check c = verify(i, run);
                done(CHECK_WEIGHT_S);
                r.checks.add(c);
                all &= c.pass;
            }
        }
        // The at-target window from the verification's own ripple at the main target: half the
        // worst peak to peak plus 10 rpm, 20 at least, the setpoint's window at most.
        double window = at(TunerSettings.WINDOW_RPM, mainIdx);
        double worst = 0.0;
        for (Check c : r.checks) if (c.rpm == main && c.hold != null) worst = Math.max(worst, c.hold.peakToPeakRpm);
        cfg.rpmTolerance = Math.round(Math.min(window, Math.max(20.0, worst / 2.0 + 10.0)));
        r.report.add(String.format(Locale.ROOT, "rpmTolerance %.0f rpm: half the worst %.0f rpm ripple at %.0f in the verification, plus 10 (20..%.0f)",
                cfg.rpmTolerance, worst, main, window));
        r.pass = all;
        if (!all) {
            for (Check c : r.checks) if (!c.pass) {
                r.failure = String.format(Locale.ROOT, "%.0f rpm (run %d): %s", c.rpm, c.run, c.missed);
                break;
            }
            r.report.add("FAIL: " + r.failure);
        }
        pasteBlock(r, dateLabel);
    }

    /** "1000 rpm (speed 4 of 6)". */
    private static String speedLabel(int i) {
        return String.format(Locale.ROOT, "%.0f rpm (speed %d of %d)", TunerSettings.SETPOINTS_RPM[i], i + 1,
                TunerSettings.SETPOINTS_RPM.length);
    }

    private int mainIndex() {
        double[] s = TunerSettings.SETPOINTS_RPM;
        int best = s.length - 1;
        for (int i = 0; i < s.length; i++) {
            if (Math.abs(s[i] - TunerSettings.TUNE_TARGET_RPM) < Math.abs(s[best] - TunerSettings.TUNE_TARGET_RPM)) best = i;
        }
        return best;
    }

    // ---- 2. feedforward ----

    private boolean sweep(Result r) {
        phase = "feedforward sweep";
        stop();
        double[] powers = TunerSettings.SWEEP_POWERS;
        List<double[]> pts = new ArrayList<>();   // {power, volts, ticks/s}
        for (double p : powers) {
            detail = String.format(Locale.ROOT, "power %.2f", p);
            openLoop = true;
            openPower = p;
            double[] vs = settle();
            r.report.add(String.format(Locale.ROOT, "sweep power %.2f: %.1f ticks/s at %.2f V%s",
                    p, vs[0], vs[1], vs[2] > 0 ? "" : " (did not settle)"));
            if (vs[2] == 0) {
                r.failure = String.format(Locale.ROOT, "the speed at power %.2f never settled (slipping belt, loose flywheel?)", p);
                r.report.add("FAIL: " + r.failure);
                stop();
                return false;
            }
            // A point that does not turn the wheel says only that kS is above it: kept out of the line.
            if (vs[0] > 1.0) pts.add(new double[] {p, vs[1], vs[0]});
        }
        stop();
        if (pts.isEmpty()) {
            // Not one point moved the encoder, full power included: the motor runs (the battery sags)
            // but nothing reads it. Seen on the robot 2026-12-12 when the encoder went dead mid-practice.
            r.failure = "the encoder read 0 at every power, full power too: check the shooter's encoder"
                    + " cable (both ends, the hub port matching the motor port, and that the turret does"
                    + " not pull it out)";
            r.report.add("FAIL: " + r.failure);
            return false;
        }
        if (pts.size() < 3) {
            r.failure = "fewer than 3 sweep points turned the flywheel";
            r.report.add("FAIL: " + r.failure);
            return false;
        }
        double[] pw = new double[pts.size()], v = new double[pts.size()], s = new double[pts.size()];
        for (int i = 0; i < pts.size(); i++) {
            pw[i] = pts.get(i)[0];
            v[i] = pts.get(i)[1];
            s[i] = pts.get(i)[2];
        }
        ShooterTuning.Feedforward ff = ShooterTuning.fitFeedforward(pw, v, s, cfg.ffReferenceVoltage);
        double rss = 0;
        for (int i = 0; i < s.length; i++) {
            double predicted = (pw[i] * v[i] / cfg.ffReferenceVoltage - ff.kS) * ff.maxTicksPerSec;
            rss += (predicted - s[i]) * (predicted - s[i]);
        }
        r.ff = ff;
        r.fitRmsTps = Math.sqrt(rss / s.length);
        r.report.add(String.format(Locale.ROOT, "feedforward: top speed %.1f ticks/s at %.1f V, kS %.4f, fit r2 %.4f, rms %.1f ticks/s",
                ff.maxTicksPerSec, cfg.ffReferenceVoltage, ff.kS, ff.r2, r.fitRmsTps));
        if (!(ff.r2 >= TunerSettings.FIT_MIN_R2)) {
            r.failure = String.format(Locale.ROOT, "the feedforward fit is poor (r2 %.4f < %.3f): check the belt and flywheel",
                    ff.r2, TunerSettings.FIT_MIN_R2);
            r.report.add("FAIL: " + r.failure);
            return false;
        }
        cfg.ffReferenceMaxTicksPerSec = ff.maxTicksPerSec;
        cfg.kF = 1.0;
        cfg.kS = ff.kS;
        return true;
    }

    /** Holds the open-loop power until the mean speed settles: {ticks/s, volts, settled 1/0}. */
    private double[] settle() {
        double start = host.seconds();
        double vSum = 0;
        int vN = 0;
        while (true) {
            if (!host.keepGoing()) throw new Aborted();
            step();
            double now = host.seconds() - start;
            vSum += host.volts();
            vN++;
            double half = TunerSettings.SETTLE_WINDOW_S / 2.0;
            double newer = ticksPerSecondBetween(half, 0.0);
            double older = ticksPerSecondBetween(2 * half, half);
            double mean = (newer + older) / 2.0;
            boolean steady = now >= Math.max(TunerSettings.SETTLE_MIN_S, TunerSettings.SETTLE_WINDOW_S)
                    && Math.abs(newer - older) <= Math.max(TunerSettings.SETTLE_DRIFT * Math.abs(mean), TunerSettings.SETTLE_FLOOR_TPS);
            if (steady) return new double[] {mean, vSum / vN, 1};
            if (now >= TunerSettings.SETTLE_MAX_S) return new double[] {mean, vSum / vN, 0};
        }
    }

    // ---- one trial ----

    /** What one trial measured. */
    static final class Trial {
        FlywheelMetrics.Step step;
        FlywheelMetrics.Hold hold;
        double recoveryS = Double.NaN;
        boolean oscillating;
        boolean rejected;
        String why = "";
        double score = Double.POSITIVE_INFINITY;

        @Override
        public String toString() {
            String s = step + "; " + hold + (Double.isNaN(recoveryS) ? "" : String.format(Locale.ROOT, "; shot back in %.2f s", recoveryS));
            return rejected ? s + "; REJECTED: " + why : s + String.format(Locale.ROOT, "; score %.2f", score);
        }
    }

    /** One trial of the working settings at setpoint {@code i}: a step in, a hold, a shot. */
    private Trial trial(int i) {
        double sp = TunerSettings.SETPOINTS_RPM[i];
        double window = at(TunerSettings.WINDOW_RPM, i);
        double from = sp >= 1000.0 ? Math.min(TunerSettings.STEP_FROM_RPM, sp / 2.0) : sp / 2.0;
        hold(from);
        runFor(TunerSettings.PRE_STEP_S);
        Samples s = new Samples();
        recording = s;
        hold(sp);
        runFor(TunerSettings.STEP_S);
        int stepEnd = s.n;
        Trial t = new Trial();
        boolean shot = isShotSetpoint(sp);
        if (shot) {
            fireShot(TunerSettings.SHOT_CUT_S);
            runFor(TunerSettings.SHOT_CUT_S);
            int cutEnd = s.n;
            runFor(TunerSettings.SHOT_RECOVER_S);
            double[] tt = s.t(), rr = s.rpm();
            t.recoveryS = FlywheelMetrics.recoveryS(tt, rr, cutEnd, s.n, sp, window);
        }
        recording = null;
        double[] tt = s.t(), rr = s.rpm(), pp = s.power();
        t.step = FlywheelMetrics.step(tt, rr, pp, 0, stepEnd, sp, window);
        int holdFrom = indexAtOrAfter(tt, tt[0] + TunerSettings.STEP_S / 2.0, stepEnd);
        t.hold = FlywheelMetrics.hold(rr, holdFrom, stepEnd, sp, window);
        t.oscillating = FlywheelMetrics.oscillating(rr, holdFrom, stepEnd, sp, window, TunerSettings.OSCILLATION_SWINGS);
        double overLimit = Math.max(TunerSettings.MAX_OVERSHOOT * sp, window);
        if (t.oscillating) reject(t, "oscillating");
        else if (Double.isNaN(t.step.settleS)) reject(t, "never settled in the window");
        else if (t.step.overshootRpm > overLimit) reject(t, String.format(Locale.ROOT, "overshoot %.0f > %.0f rpm", t.step.overshootRpm, overLimit));
        else if (t.hold.peakToPeakRpm > TunerSettings.SEARCH_RIPPLE_SHARE * at(TunerSettings.RIPPLE_MAX_RPM, i))
            reject(t, String.format(Locale.ROOT, "ripple %.0f > %.0f rpm (%.0f %% of the pass bar, for margin)", t.hold.peakToPeakRpm,
                    TunerSettings.SEARCH_RIPPLE_SHARE * at(TunerSettings.RIPPLE_MAX_RPM, i), 100 * TunerSettings.SEARCH_RIPPLE_SHARE));
        else if (shot && Double.isNaN(t.recoveryS)) reject(t, "the shot never recovered");
        if (!t.rejected) t.score = t.step.settleS + 0.5 * t.step.riseS + (shot ? t.recoveryS : 0.0)
                + TunerSettings.RIPPLE_SCORE_S * t.hold.peakToPeakRpm / at(TunerSettings.RIPPLE_MAX_RPM, i);
        return t;
    }

    private static void reject(Trial t, String why) {
        t.rejected = true;
        t.why = why;
    }

    private static boolean isShotSetpoint(double sp) {
        for (double s : TunerSettings.SHOT_SETPOINTS_RPM) if (Math.abs(s - sp) < 1e-6) return true;
        return false;
    }

    private static int indexAtOrAfter(double[] t, double time, int limit) {
        for (int i = 0; i < limit; i++) if (t[i] >= time) return i;
        return Math.max(0, limit - 1);
    }

    // ---- 3. filters ----

    private enum Filter { RPM, POWER, DERIVATIVE }

    private double pickFilter(Result r, String name, double[] candidates, int i, Filter which) {
        double sp = TunerSettings.SETPOINTS_RPM[i];
        phase = "filters at " + Math.round(sp) + " rpm";
        double best = candidates[0];
        Trial bestT = null;
        for (double a : candidates) {
            detail = String.format(Locale.ROOT, "%s %.2f", name, a);
            if (which == Filter.RPM) cfg.rpmFilterAlpha = a;
            else if (which == Filter.POWER) cfg.powerSmoothingAlpha = a;
            else cfg.derivativeAlpha = a;
            Trial t = trial(i);
            r.report.add(String.format(Locale.ROOT, "%s %.2f at %.0f: %s", name, a, sp, t));
            if (bestT == null) {
                best = a;
                bestT = t;
                continue;
            }
            boolean smootherHelps = !t.rejected
                    && t.hold.peakToPeakRpm <= (1.0 - TunerSettings.FILTER_MIN_RIPPLE_GAIN) * bestT.hold.peakToPeakRpm
                    && recoveryNoWorse(t, bestT);
            if (bestT.rejected && !t.rejected || smootherHelps) {
                best = a;
                bestT = t;
            }
        }
        r.report.add(String.format(Locale.ROOT, "-> %s %.2f (ripple %.0f rpm; the least smoothing unless more cut the ripple %.0f %%)",
                name, best, bestT.hold.peakToPeakRpm, 100 * TunerSettings.FILTER_MIN_RIPPLE_GAIN));
        return best;
    }

    private static boolean recoveryNoWorse(Trial t, Trial base) {
        if (Double.isNaN(base.recoveryS)) return true;
        return !Double.isNaN(t.recoveryS) && t.recoveryS <= base.recoveryS * 1.2 + 0.05;
    }

    // ---- 4. gains per setpoint ----

    private SetpointResult tuneSetpoint(Result r, int i, double maxRpm) {
        double sp = TunerSettings.SETPOINTS_RPM[i];
        SetpointResult out = new SetpointResult();
        out.rpm = sp;
        phase = speedLabel(i) + ": kP search";
        cfg.gainScheduleRpm = null;
        cfg.kI = 0.0;
        cfg.kD = 0.0;
        double bestKp = Double.NaN;
        Trial bestT = null;
        Trial leastBad = null;
        double leastBadKp = Double.NaN;
        int rejectsAfterPass = 0;
        int noGain = 0;
        for (double g : TunerSettings.LOOP_GAINS) {
            cfg.kP = g / maxRpm;
            detail = String.format(Locale.ROOT, "kP %.6f (loop gain %.2f)", cfg.kP, g);
            Trial t = trial(i);
            r.report.add(String.format(Locale.ROOT, "%.0f rpm kP %.6f: %s", sp, cfg.kP, t));
            if (!t.rejected) {
                rejectsAfterPass = 0;
                if (bestT == null || t.score < bestT.score) {
                    bestT = t;
                    bestKp = cfg.kP;
                    noGain = 0;
                } else if (++noGain >= TunerSettings.KP_STOP_AFTER_NO_GAIN) {
                    break;   // more gain stopped helping
                }
            } else {
                // The nearest miss: the reject that spent the most of its hold in the window.
                if (leastBad == null || t.hold.inWindow > leastBad.hold.inWindow) {
                    leastBad = t;
                    leastBadKp = cfg.kP;
                }
                if (bestT != null && ++rejectsAfterPass >= 2) break;   // past the useful range
            }
        }
        if (bestT == null) {
            out.failed = true;
            out.failure = leastBad == null ? "no trial" : String.format(Locale.ROOT, "best was kP %.6f: %s", leastBadKp, leastBad.why);
            return out;
        }
        out.kP = bestKp * TunerSettings.KP_MARGIN;
        cfg.kP = out.kP;
        phase = speedLabel(i) + ": kP check";
        Trial base = trial(i);
        r.report.add(String.format(Locale.ROOT, "%.0f rpm kP %.6f (best %.6f x %.2f): %s", sp, out.kP, bestKp, TunerSettings.KP_MARGIN, base));
        if (base.rejected) {
            // The margin made it worse (too slow to settle): keep the best itself.
            out.kP = bestKp;
            cfg.kP = bestKp;
            base = bestT;
        }
        out.chosenBy = String.format(Locale.ROOT, "best score %.2f at kP %.6f", bestT.score, bestKp);

        // kD: only if it cuts the ripple.
        phase = speedLabel(i) + ": kD";
        double bestKd = 0.0;
        Trial kdBase = base;
        for (double tau : TunerSettings.KD_TAUS_S) {
            cfg.kD = out.kP * tau;
            detail = String.format(Locale.ROOT, "kD %.7f", cfg.kD);
            Trial t = trial(i);
            r.report.add(String.format(Locale.ROOT, "%.0f rpm kD %.7f: %s", sp, cfg.kD, t));
            if (!t.rejected && t.hold.peakToPeakRpm <= (1.0 - TunerSettings.KD_MIN_RIPPLE_GAIN) * kdBase.hold.peakToPeakRpm
                    && t.score <= kdBase.score * 1.1) {
                bestKd = cfg.kD;
                kdBase = t;
            }
        }
        cfg.kD = bestKd;
        out.kD = bestKd;
        if (bestKd > 0 && i == mainIndex()) {
            cfg.derivativeAlpha = pickFilter(r, "derivativeAlpha", TunerSettings.DERIVATIVE_ALPHAS, i, Filter.DERIVATIVE);
        }

        // kI: only if a mean error is left.
        phase = speedLabel(i) + ": kI";
        double meanTol = Math.min(TunerSettings.KI_IF_MEAN_TOL_SHARE * at(TunerSettings.MEAN_TOL_RPM, i),
                TunerSettings.KI_IF_MEAN_ERROR_OVER * Math.max(sp, 1000.0));
        out.kI = 0.0;
        double limitBefore = cfg.integralLimit;
        double fullTol = at(TunerSettings.MEAN_TOL_RPM, i);
        if (Math.abs(kdBase.hold.meanErrorRpm) > meanTol) {
            // The calmest kI that best removes the mean error: the smallest that gets under the
            // trigger, else the one with the least error, if that is inside the full tolerance.
            Trial bestKiT = null;
            double bestKi = 0.0;
            for (double rate : TunerSettings.KI_RATES) {
                cfg.kI = out.kP * rate;
                cfg.integralLimit = TunerSettings.INTEGRAL_MAX_POWER / cfg.kI;
                detail = String.format(Locale.ROOT, "kI %.7f", cfg.kI);
                Trial t = trial(i);
                r.report.add(String.format(Locale.ROOT, "%.0f rpm kI %.7f: %s", sp, cfg.kI, t));
                if (t.rejected) continue;
                if (bestKiT == null || Math.abs(t.hold.meanErrorRpm) < Math.abs(bestKiT.hold.meanErrorRpm)) {
                    bestKiT = t;
                    bestKi = cfg.kI;
                }
                if (Math.abs(t.hold.meanErrorRpm) <= meanTol) break;
            }
            if (bestKiT != null && Math.abs(bestKiT.hold.meanErrorRpm) <= fullTol
                    && Math.abs(bestKiT.hold.meanErrorRpm) < Math.abs(kdBase.hold.meanErrorRpm)) {
                out.kI = bestKi;
                kdBase = bestKiT;
            } else {
                r.report.add(String.format(Locale.ROOT, "%.0f rpm: no kI brought the %.1f rpm mean error inside +-%.0f",
                        sp, kdBase.hold.meanErrorRpm, fullTol));
            }
        }
        cfg.integralLimit = out.kI > 0 ? TunerSettings.INTEGRAL_MAX_POWER / out.kI : limitBefore;
        cfg.kI = out.kI;
        r.report.add(String.format(Locale.ROOT, "-> %.0f rpm: kP %.6f, kI %.7f, kD %.7f (%s)", sp, out.kP, out.kI, out.kD, out.chosenBy));
        return out;
    }

    // ---- 6. verification ----

    private Check verify(int i, int run) {
        double sp = TunerSettings.SETPOINTS_RPM[i];
        double window = at(TunerSettings.WINDOW_RPM, i);
        Check c = new Check();
        c.rpm = sp;
        c.run = run;
        phase = "verify run " + run + " of " + TunerSettings.VERIFY_REPEATS + ", " + speedLabel(i);
        detail = "";
        // Settle: from wherever it was into the window, up to 4 s.
        hold(sp);
        double start = host.seconds();
        while (host.seconds() - start < 4.0) {
            if (!host.keepGoing()) throw new Aborted();
            step();
            if (host.seconds() - start > 0.3 && Math.abs(scoreRpm() - sp) <= window) {
                c.settleS = host.seconds() - start;
                break;
            }
        }
        runFor(0.5);
        Samples s = new Samples();
        recording = s;
        runFor(TunerSettings.HOLD_S);
        int holdEnd = s.n;
        c.hold = FlywheelMetrics.hold(s.rpm(), 0, holdEnd, sp, window);
        List<String> missed = new ArrayList<>();
        double meanTol = at(TunerSettings.MEAN_TOL_RPM, i);
        if (Double.isNaN(c.settleS)) missed.add("never reached the window in 4 s");
        if (Math.abs(c.hold.meanErrorRpm) > meanTol)
            missed.add(String.format(Locale.ROOT, "mean error %+.1f > +-%.0f rpm", c.hold.meanErrorRpm, meanTol));
        if (c.hold.inWindow < TunerSettings.MIN_IN_WINDOW)
            missed.add(String.format(Locale.ROOT, "%.0f %% in +-%.0f < %.0f %%", 100 * c.hold.inWindow, window, 100 * TunerSettings.MIN_IN_WINDOW));
        if (c.hold.peakToPeakRpm > at(TunerSettings.RIPPLE_MAX_RPM, i))
            missed.add(String.format(Locale.ROOT, "ripple %.0f > %.0f rpm", c.hold.peakToPeakRpm, at(TunerSettings.RIPPLE_MAX_RPM, i)));
        if (isShotSetpoint(sp)) {
            fireShot(TunerSettings.SHOT_CUT_S);
            runFor(TunerSettings.SHOT_CUT_S);
            int cutEnd = s.n;
            runFor(TunerSettings.SHOT_RECOVER_S);
            c.recoveryS = FlywheelMetrics.recoveryS(s.t(), s.rpm(), cutEnd, s.n, sp, window);
            if (!(c.recoveryS <= TunerSettings.MAX_RECOVERY_S))
                missed.add(String.format(Locale.ROOT, "shot recovery %.2f > %.2f s", c.recoveryS, TunerSettings.MAX_RECOVERY_S));
        }
        if (i == mainIndex()) {
            int burstStart = s.n;
            for (int k = 0; k < TunerSettings.BURST_SHOTS; k++) {
                fireShot(TunerSettings.SHOT_CUT_S);
                runFor(TunerSettings.SHOT_CUT_S);
                if (k < TunerSettings.BURST_SHOTS - 1) runFor(Math.max(0.0, TunerSettings.BURST_SPACING_S - TunerSettings.SHOT_CUT_S));
            }
            int lastCutEnd = s.n;
            runFor(TunerSettings.SHOT_RECOVER_S);
            c.burstMinRpm = FlywheelMetrics.min(s.rpm(), burstStart, s.n);
            c.burstRecoveryS = FlywheelMetrics.recoveryS(s.t(), s.rpm(), lastCutEnd, s.n, sp, window);
            if (!(c.burstRecoveryS <= TunerSettings.MAX_RECOVERY_S))
                missed.add(String.format(Locale.ROOT, "burst recovery %.2f > %.2f s", c.burstRecoveryS, TunerSettings.MAX_RECOVERY_S));
        }
        recording = null;
        c.pass = missed.isEmpty();
        c.missed = String.join("; ", missed);
        return c;
    }

    // ---- output ----

    /** The table of checks, one line per setpoint and run. */
    public static List<String> table(Result r) {
        List<String> out = new ArrayList<>();
        out.add("  rpm run  mean  std  p2p  in-win settle shot  burst(min/back)  result");
        for (Check c : r.checks) {
            out.add(String.format(Locale.ROOT, "%5.0f  %d  %+5.1f %4.1f %4.0f  %4.0f%%  %5.2f %5s  %s  %s",
                    c.rpm, c.run, c.hold.meanErrorRpm, c.hold.stdRpm, c.hold.peakToPeakRpm, 100 * c.hold.inWindow,
                    c.settleS, Double.isNaN(c.recoveryS) ? "-" : String.format(Locale.ROOT, "%.2f", c.recoveryS),
                    Double.isNaN(c.burstMinRpm) ? "      -        "
                            : String.format(Locale.ROOT, "%5.0f / %.2f s", c.burstMinRpm, c.burstRecoveryS),
                    c.pass ? "PASS" : "FAIL: " + c.missed));
        }
        return out;
    }

    private void pasteBlock(Result r, String dateLabel) {
        List<String> p = r.paste;
        p.add(String.format(Locale.ROOT, "// %s: %s by the V2 Shooter Tuner (%s), battery %.2f V at the start;",
                field, r.pass ? "CALIBRATED FROM ROBOT" : "NOT VERIFIED (FAIL), do not paste", dateLabel, r.startVolts));
        p.add(String.format(Locale.ROOT, "// feedforward sweep r2 %.4f, rms %.1f ticks/s; verified %d x at %s rpm.",
                r.ff.r2, r.fitRmsTps, TunerSettings.VERIFY_REPEATS, joined(TunerSettings.SETPOINTS_RPM, "%.0f")));
        p.add(String.format(Locale.ROOT, "%s.ffReferenceVoltage = %.1f;", field, cfg.ffReferenceVoltage));
        p.add(String.format(Locale.ROOT, "%s.ffReferenceMaxTicksPerSec = %.1f;", field, cfg.ffReferenceMaxTicksPerSec));
        p.add(String.format(Locale.ROOT, "%s.kF = %.1f;", field, cfg.kF));
        p.add(String.format(Locale.ROOT, "%s.kS = %.4f;", field, cfg.kS));
        p.add(String.format(Locale.ROOT, "%s.kP = %.6f;", field, cfg.kP));
        p.add(String.format(Locale.ROOT, "%s.kI = %.7f;", field, cfg.kI));
        p.add(String.format(Locale.ROOT, "%s.kD = %.7f;", field, cfg.kD));
        p.add(String.format(Locale.ROOT, "%s.integralLimit = %.1f;", field, cfg.integralLimit));
        p.add(String.format(Locale.ROOT, "%s.derivativeAlpha = %.2f;", field, cfg.derivativeAlpha));
        p.add(String.format(Locale.ROOT, "%s.rpmFilterAlpha = %.2f;", field, cfg.rpmFilterAlpha));
        p.add(String.format(Locale.ROOT, "%s.powerSmoothingAlpha = %.2f;", field, cfg.powerSmoothingAlpha));
        p.add(String.format(Locale.ROOT, "%s.rpmTolerance = %.0f;", field, cfg.rpmTolerance));
        if (cfg.gainScheduleRpm != null) {
            p.add(String.format(Locale.ROOT, "%s.gainScheduleRpm = new double[] {%s};", field, joined(cfg.gainScheduleRpm, "%.1f")));
            p.add(String.format(Locale.ROOT, "%s.gainScheduleKp = new double[] {%s};", field, joined(cfg.gainScheduleKp, "%.6f")));
            p.add(String.format(Locale.ROOT, "%s.gainScheduleKi = new double[] {%s};", field, joined(cfg.gainScheduleKi, "%.7f")));
            p.add(String.format(Locale.ROOT, "%s.gainScheduleKd = new double[] {%s};", field, joined(cfg.gainScheduleKd, "%.7f")));
        }
    }

    /** The current working settings as paste-ready lines (manual mode). */
    public List<String> currentBlock(String label) {
        Result r = new Result();
        r.ff = new ShooterTuning.Feedforward(cfg.kS, cfg.ffReferenceMaxTicksPerSec, Double.NaN);
        r.startVolts = host.volts();
        pasteBlock(r, label);
        r.paste.set(0, String.format(Locale.ROOT, "// %s: SET BY HAND in the V2 Shooter Tuner (%s), battery %.2f V.", field, label, r.startVolts));
        r.paste.remove(1);
        return r.paste;
    }

    private static String joined(double[] a, String fmt) {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < a.length; i++) {
            if (i > 0) b.append(", ");
            b.append(String.format(Locale.ROOT, fmt, a[i]));
        }
        return b.toString();
    }

    /** Copies every tuned setting from {@code from} into {@code to} (the robot's live Config). */
    public static void apply(ShooterController.Config from, ShooterController.Config to) {
        to.ffReferenceVoltage = from.ffReferenceVoltage;
        to.ffReferenceMaxTicksPerSec = from.ffReferenceMaxTicksPerSec;
        to.kF = from.kF;
        to.kS = from.kS;
        to.kP = from.kP;
        to.kI = from.kI;
        to.kD = from.kD;
        to.integralLimit = from.integralLimit;
        to.derivativeAlpha = from.derivativeAlpha;
        to.rpmFilterAlpha = from.rpmFilterAlpha;
        to.powerSmoothingAlpha = from.powerSmoothingAlpha;
        to.rpmTolerance = from.rpmTolerance;
        to.gainScheduleRpm = from.gainScheduleRpm == null ? null : from.gainScheduleRpm.clone();
        to.gainScheduleKp = from.gainScheduleKp == null ? null : from.gainScheduleKp.clone();
        to.gainScheduleKi = from.gainScheduleKi == null ? null : from.gainScheduleKi.clone();
        to.gainScheduleKd = from.gainScheduleKd == null ? null : from.gainScheduleKd.clone();
    }

    /** A full copy of a Config (the tuner works on a copy, never the robot's own). */
    public static ShooterController.Config copy(ShooterController.Config c) {
        ShooterController.Config d = new ShooterController.Config();
        d.label = c.label;
        d.ticksPerRev = c.ticksPerRev;
        d.targetRpm = c.targetRpm;
        d.allowReverse = c.allowReverse;
        apply(c, d);
        return d;
    }

    /** Growable sample arrays. */
    static final class Samples {
        private double[] t = new double[256], r = new double[256], p = new double[256];
        int n = 0;

        void add(double time, double rpm, double power) {
            if (n == t.length) {
                t = java.util.Arrays.copyOf(t, n * 2);
                r = java.util.Arrays.copyOf(r, n * 2);
                p = java.util.Arrays.copyOf(p, n * 2);
            }
            t[n] = time;
            r[n] = rpm;
            p[n] = power;
            n++;
        }

        double[] t() {
            return java.util.Arrays.copyOf(t, n);
        }

        double[] rpm() {
            return java.util.Arrays.copyOf(r, n);
        }

        double[] power() {
            return java.util.Arrays.copyOf(p, n);
        }
    }

    /** Rolling statistics for manual mode: the last {@code seconds} of score speed. */
    public FlywheelMetrics.Hold liveHold(double seconds, double windowRpm) {
        int last = (histStart + histCount - 1) % HIST;
        if (histCount < 3) return FlywheelMetrics.hold(new double[0], 0, 0, 0, windowRpm);
        // The score speed each loop recorded, over the last {@code seconds}.
        List<Double> rpms = new ArrayList<>();
        double now = histT[last];
        for (int k = histCount - 1; k >= 0; k--) {
            int idx = (histStart + k) % HIST;
            if (now - histT[idx] > seconds) break;
            rpms.add(histScore[idx]);
        }
        double[] a = new double[rpms.size()];
        for (int k = 0; k < a.length; k++) a[k] = rpms.get(k);
        return FlywheelMetrics.hold(a, 0, a.length, controller.getTargetRpm(), windowRpm);
    }
}
