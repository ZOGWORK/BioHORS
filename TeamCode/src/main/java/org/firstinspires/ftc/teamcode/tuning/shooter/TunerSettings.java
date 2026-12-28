package org.firstinspires.ftc.teamcode.tuning.shooter;

/**
 * The shooter tuner's settings: what it tunes at, how it searches, and the pass bar. Live in
 * Panels. Speeds are flywheel rpm, times seconds, powers [0, 1].
 */
public final class TunerSettings {

    private TunerSettings() {
    }

    // ===== Where it tunes =====
    /** The speeds it tunes and verifies, rpm, ascending. SET BY HAND (the team, 2026-12-12: first
     *  "at 50 100 500 1000 2000 and 3100 RPM", then "just the 50, 100 and like 3100" to make it
     *  shorter; 500 kept because V2 TeleOp idles there; then, 2026-12-13, "we dont need 50 just the
     *  shoot rpm": 50 and 100 are never used on the robot, and 100 failed the first chain-change tune,
     *  so only the idle and the shooting speed). Each becomes a point of the gain schedule:
     *  speeds between two points get gains blended between them (auto's 3000 is next to 3100). */
    public static double[] SETPOINTS_RPM = {500.0, 3120.0};
    /** The main speed: the filters are chosen here, and its gains are the plain kP / kI / kD.
     *  SET BY HAND (the team, 2026-12-12: "make it go to 3100 rpm and make sure it holds that"; 3120,
     *  the shooting speed, from 2026-12-13). */
    public static double TUNE_TARGET_RPM = 3120.0;
    /** Speeds at which a shot (a short power cut) is fired and its recovery scored. SET BY HAND
     *  (the manager's spec, 2026-12-12: at 2000 and 3100; 2000 is no longer tuned). */
    public static double[] SHOT_SETPOINTS_RPM = {3120.0};

    // ===== Safety =====
    /** No tune below this battery voltage at the start: sag skews the feedforward. SET BY HAND
     *  (the manager's spec, 2026-12-12). */
    public static double MIN_BATTERY_V = 11.5;

    // ===== Time (the team, 2026-12-28: under 2 minutes) =====
    /** The searches stop here with the best so far, seconds from the start. SET BY HAND. */
    public static double SEARCH_BUDGET_S = 85.0;
    /** The tune ends here whatever happens: FAIL, nothing applied. */
    public static double MAX_TUNE_S = 118.0;

    // ===== Feedforward sweep =====
    /** Open-loop powers swept. SET BY HAND: low ones for kS and the slow setpoints, up to full. */
    public static double[] SWEEP_POWERS = {0.15, 0.4, 0.7, 1.0};
    /** Steady = the mean speed of the newer half of this window within SETTLE_DRIFT of the older
     *  half. Means, not single readings: the hub's velocity steps by about 43 rpm. SET FROM SIM
     *  (2026-12-12): V1's 1 % stopped while the flywheel still crept up, and read the top speed
     *  1 % low (1870.8 against the sim's 1889.1 ticks/s); 0.3 % and at least 1.2 s. */
    public static double SETTLE_WINDOW_S = 0.6;
    public static double SETTLE_DRIFT = 0.003;
    /** ... or within this many ticks/s, for slow points. SET BY HAND. */
    public static double SETTLE_FLOOR_TPS = 3.0;
    public static double SETTLE_MIN_S = 0.8;
    /** It must stay steady this long. SET FROM SIM (2026-12-28: without it the top speed read 4 % low). */
    public static double SETTLE_STAY_S = 0.2;
    public static double SETTLE_MAX_S = 5.0;
    /** Still drifting by no more than this at SETTLE_MAX_S is accepted; more fails the tune. SET BY HAND. */
    public static double SETTLE_DRIFT_MAX = 0.02;
    /** The fit must explain at least this much of the sweep (r squared), or the tune stops: a
     *  slipping belt or a loose flywheel. SET BY HAND (V1's Shooter Tuner used 0.98). */
    public static double FIT_MIN_R2 = 0.98;

    // ===== Measuring speed for scoring =====
    /** Speed for scoring (FlywheelTunerCore.scoreRpm): from WINDOW_SLOW_BELOW_RPM up, the mean of
     *  the hub's velocity over SCORE_WINDOW_S; below it, the encoder position change over
     *  SCORE_WINDOW_SLOW_S (one count over 0.25 s is about 8.6 rpm, SPEC arithmetic, 28 ticks/rev). */
    public static double SCORE_WINDOW_S = 0.1;
    public static double SCORE_WINDOW_SLOW_S = 0.25;
    public static double WINDOW_SLOW_BELOW_RPM = 1000.0;

    // ===== Search =====
    /** kP candidates as loop gain: kP = gain / (top speed in rpm at 12 V), ascending. The robot's
     *  hand-set kP 0.02 is about 81. SET BY HAND; 128 is about kP 0.03, over the measured limit. */
    public static double[] LOOP_GAINS = {4.0, 8.0, 16.0, 32.0, 48.0, 64.0, 96.0, 128.0};
    /** The highest kP that scores within this many seconds of the best is taken: an aggressive P (the
     *  team, 2026-12-28), as long as it holds as steady. SET BY HAND. */
    public static double KP_SCORE_SLACK_S = 0.08;
    /** The chosen kP is backed off to this share, for margin. SET BY HAND (the manager's spec: ~15 %). */
    public static double KP_MARGIN = 0.85;
    /** kD candidates as kD = kP x tau, seconds. SET BY HAND. */
    public static double[] KD_TAUS_S = {0.01, 0.02};
    /** A kD is kept only if it cuts the ripple by at least this share. SET BY HAND. */
    public static double KD_MIN_RIPPLE_GAIN = 0.10;
    /** kI candidates as kI = kP x rate, 1/s, smallest first. SET BY HAND. */
    public static double[] KI_RATES = {0.5, 1.0, 2.0, 4.0};
    /** kI is tried only if the mean error is over this share of the setpoint's MEAN_TOL_RPM. SET FROM
     *  SIM (2026-12-12: searched at -8 and verified at -12.5 against +-10). */
    public static double KI_IF_MEAN_TOL_SHARE = 0.5;
    /** The integral may add at most this much power (integralLimit = this / kI). SET BY HAND. */
    public static double INTEGRAL_MAX_POWER = 0.1;
    /** While searching, a trial's ripple must be under this share of RIPPLE_MAX_RPM, so the chosen
     *  settings pass the verification with margin, not on the edge. SET BY HAND. */
    public static double SEARCH_RIPPLE_SHARE = 0.8;
    /** The score adds the ripple: this many seconds for ripple at the pass bar, so a calmer
     *  setting wins over a slightly faster one. SET FROM SIM (2026-12-12: without it the fastest kP
     *  at 2000 rpm passed a 1.5 s search hold and rippled 64 rpm over the 5 s verification). */
    public static double RIPPLE_SCORE_S = 0.5;
    /** The kP search also stops after this many passes in a row that do not beat the best. */
    public static int KP_STOP_AFTER_NO_GAIN = 3;
    /** Hard reject: overshoot over this share of the target (or the setpoint's window, if bigger). */
    public static double MAX_OVERSHOOT = 0.03;
    /** Hard reject: this many full swings past +-window around the target is an oscillation. */
    public static int OSCILLATION_SWINGS = 3;

    // ===== One trial: a shot at speed, the recovery, then a steady hold =====
    /** A shot: the power cut for this long. SET BY HAND (the manager's spec: 0.15 s). */
    public static double SHOT_CUT_S = 0.15;
    public static double TRIAL_RECOVER_S = 0.9;
    public static double TRIAL_HOLD_S = 1.0;
    /** The longest wait for the wheel to reach a speed before a trial. */
    public static double ARRIVE_MAX_S = 5.0;

    // ===== Bang-bang =====
    /** Bands tried (ShooterController.Config.bangBangRpm), narrowest first. SET FROM
     *  SIM (2026-12-28): 50 is about one step of the encoder (43 rpm) and chattered at full power. */
    public static double[] BANG_BANG_RPMS = {100.0, 150.0, 250.0, 400.0};
    /** Each spin-up starts from this share of the shooting speed, and is watched for BANG_STEP_S. */
    public static double BANG_FROM_SHARE = 0.5;
    public static double BANG_STEP_S = 1.8;
    /** A wider band must settle at least this much sooner to replace a narrower one. SET BY HAND. */
    public static double BANG_MIN_GAIN_S = 0.03;

    // ===== Pass bar (verification) =====
    // 50 and 100 rpm: SET FROM ROBOT (the first robot tune, 2026-12-12). Near kS (0.09 power) the
    // flywheel sticks and breaks free: at 50 rpm its best trials overshot 33-40 rpm and held 89-92 %
    // in +-25, so +-40 (ripple 80) at 50; at 100, overshoots of 22-38 and a 10.8 rpm mean error, so
    // +-30 and a mean of +-15. These are what the hardware does there, not a target missed.
    /** Per setpoint (same order as SETPOINTS_RPM): the window, rpm. 1000 and up: the manager's spec
     *  (+-50). Below: honest for a 28-tick encoder (scored over 0.25 s, about 8.6 rpm a count). */
    public static double[] WINDOW_RPM = {30.0, 50.0};
    /** Per setpoint: the mean error allowed, rpm. 1000 and up: the manager's spec (+-15). */
    public static double[] MEAN_TOL_RPM = {15.0, 15.0};
    /** Per setpoint: hard reject on ripple, peak to peak, rpm. 1000 and up: SET BY HAND (the
     *  manager's spec: 60). 50 / 100 / 500: SET FROM SIM (2026-12-12), twice the window, i.e. "stays
     *  in the window": with the 28-tick encoder at 50 rpm the speed scored over 0.25 s moves in
     *  8.6 rpm counts and held +-20 rpm (p2p 41) with 100 % in +-25. That is the honest accuracy
     *  there; 40 was a guess that the encoder cannot meet. */
    public static double[] RIPPLE_MAX_RPM = {60.0, 60.0};
    /** Share of the hold that must be in the window. SET BY HAND (the manager's spec: 95 %). */
    public static double MIN_IN_WINDOW = 0.95;
    /** Seconds a shot may take to be back in the window. SET BY HAND. */
    public static double MAX_RECOVERY_S = 0.8;
    /** The verification hold, seconds. SET BY HAND (5 before the 2 minute limit). */
    public static double HOLD_S = 3.0;
    /** A speed that misses is tried again, with its gains times RETRY_BACKOFF, up to VERIFY_TRIES times
     *  in all and only with VERIFY_RETRY_NEEDS_S left before MAX_TUNE_S. SET BY HAND. */
    public static int VERIFY_TRIES = 3;
    public static double RETRY_BACKOFF = 0.7;
    public static double VERIFY_RETRY_NEEDS_S = 14.0;
    /** The 3-shot burst at TUNE_TARGET_RPM: cuts this far apart. SET BY HAND (the spec: 0.4 s). */
    public static int BURST_SHOTS = 3;
    public static double BURST_SPACING_S = 0.4;

    /** The value of a per-setpoint table for setpoint {@code i}, or its last entry. */
    static double at(double[] table, int i) {
        return table[Math.min(i, table.length - 1)];
    }
}
