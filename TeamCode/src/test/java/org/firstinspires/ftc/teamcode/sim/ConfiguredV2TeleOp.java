package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.teleop.V2TeleOp;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;

/**
 * The V2 teleop, unchanged, with the intake-current calibration set first (as the team will set
 * it from "Intake amps" on the robot). Like {@link ConfiguredTeleOp}: SimLoop's sim-clock class
 * loader has its own copy of V2Constants, so the test passes the values on OpMode.blackboard and
 * this sets them in that copy, then puts them back.
 */
public final class ConfiguredV2TeleOp extends V2TeleOp {

    static final String CLASS = "org.firstinspires.ftc.teamcode.sim.ConfiguredV2TeleOp";
    static final String EMPTY_AMPS = "sim.v2.intakeEmptyAmps";
    static final String FULL_AMPS = "sim.v2.intakeFullAmps";
    static final String BALL_SPEED = "sim.v2.ballGroundSpeedInPerS";
    /** V2Constants.HOOD_ENABLED for this run (off on the robot: the hood servo was removed). */
    static final String HOOD_ENABLED = "sim.v2.hoodEnabled";
    /** V2Constants.BALL_PROBE_AT_PLAY for this run (off on the robot). */
    static final String PROBE_AT_PLAY = "sim.v2.ballProbeAtPlay";
    /** V2Constants.SHOOTER_ALWAYS_FULL for this run (on on the robot). */
    static final String ALWAYS_FULL = "sim.v2.shooterAlwaysFull";
    /** V2Constants.TURRET_AIM_THROUGH_POSE_FAULT for this run (on on the robot). */
    static final String AIM_THROUGH_FAULT = "sim.v2.turretAimThroughPoseFault";
    /** V2Constants.POSE_CHECK_OFF_FIELD for this run (off on the robot). */
    static final String CHECK_OFF_FIELD = "sim.v2.poseCheckOffField";
    /** V2Constants.GATE_TOGGLE_ON_B for this run (off on the robot). */
    static final String GATE_ON_B = "sim.v2.gateToggleOnB";
    /** The match log's folder and file (RlogTelemetry); with them set, the teleop logs there, live server off. */
    static final String LOG_DIR = "sim.v2.logDir";
    static final String LOG_FILE = "sim.v2.logFile";
    /** Put here at the start: a setter for this OpMode's own V2Constants.FLOWER_BAR_DOWN, so a test
     *  can change it mid-run the way Panels does on the robot. */
    static final String SET_BAR_DOWN = "sim.v2.setFlowerBarDown";

    @Override
    public void runOpMode() {
        double savedEmpty = V2Constants.INTAKE_EMPTY_AMPS;
        double savedFull = V2Constants.INTAKE_FULL_AMPS;
        double savedBall = V2Constants.BALL_GROUND_SPEED_IN_PER_S;
        String savedDir = RlogTelemetry.DIR, savedFile = RlogTelemetry.FILE_NAME;
        boolean savedLive = RlogTelemetry.LIVE_SERVER;
        boolean savedHood = V2Constants.HOOD_ENABLED;
        boolean savedProbe = V2Constants.BALL_PROBE_AT_PLAY;
        boolean savedAlwaysFull = V2Constants.SHOOTER_ALWAYS_FULL;
        boolean savedAimThrough = V2Constants.TURRET_AIM_THROUGH_POSE_FAULT;
        boolean savedCheckOffField = V2Constants.POSE_CHECK_OFF_FIELD;
        boolean savedGateOnB = V2Constants.GATE_TOGGLE_ON_B;
        double savedBarDown = V2Constants.FLOWER_BAR_DOWN;
        blackboard.put(SET_BAR_DOWN, (java.util.function.DoubleConsumer) v -> V2Constants.FLOWER_BAR_DOWN = v);
        try {
            if (blackboard.containsKey(GATE_ON_B)) V2Constants.GATE_TOGGLE_ON_B = (Boolean) blackboard.get(GATE_ON_B);
            if (blackboard.containsKey(CHECK_OFF_FIELD)) V2Constants.POSE_CHECK_OFF_FIELD = (Boolean) blackboard.get(CHECK_OFF_FIELD);
            if (blackboard.containsKey(AIM_THROUGH_FAULT)) V2Constants.TURRET_AIM_THROUGH_POSE_FAULT = (Boolean) blackboard.get(AIM_THROUGH_FAULT);
            if (blackboard.containsKey(ALWAYS_FULL)) V2Constants.SHOOTER_ALWAYS_FULL = (Boolean) blackboard.get(ALWAYS_FULL);
            if (blackboard.containsKey(PROBE_AT_PLAY)) V2Constants.BALL_PROBE_AT_PLAY = (Boolean) blackboard.get(PROBE_AT_PLAY);
            if (blackboard.containsKey(HOOD_ENABLED)) V2Constants.HOOD_ENABLED = (Boolean) blackboard.get(HOOD_ENABLED);
            if (blackboard.containsKey(EMPTY_AMPS)) V2Constants.INTAKE_EMPTY_AMPS = (Double) blackboard.get(EMPTY_AMPS);
            if (blackboard.containsKey(FULL_AMPS)) V2Constants.INTAKE_FULL_AMPS = (Double) blackboard.get(FULL_AMPS);
            if (blackboard.containsKey(BALL_SPEED)) V2Constants.BALL_GROUND_SPEED_IN_PER_S = (Double) blackboard.get(BALL_SPEED);
            if (blackboard.containsKey(LOG_DIR)) {
                RlogTelemetry.DIR = (String) blackboard.get(LOG_DIR);
                RlogTelemetry.FILE_NAME = (String) blackboard.get(LOG_FILE);
                RlogTelemetry.LIVE_SERVER = false;   // no port opened in a test
            }
            super.runOpMode();
        } finally {
            blackboard.remove(SET_BAR_DOWN);
            V2Constants.FLOWER_BAR_DOWN = savedBarDown;
            V2Constants.HOOD_ENABLED = savedHood;
            V2Constants.BALL_PROBE_AT_PLAY = savedProbe;
            V2Constants.SHOOTER_ALWAYS_FULL = savedAlwaysFull;
            V2Constants.TURRET_AIM_THROUGH_POSE_FAULT = savedAimThrough;
            V2Constants.POSE_CHECK_OFF_FIELD = savedCheckOffField;
            V2Constants.GATE_TOGGLE_ON_B = savedGateOnB;
            V2Constants.INTAKE_EMPTY_AMPS = savedEmpty;
            V2Constants.INTAKE_FULL_AMPS = savedFull;
            V2Constants.BALL_GROUND_SPEED_IN_PER_S = savedBall;
            RlogTelemetry.DIR = savedDir;
            RlogTelemetry.FILE_NAME = savedFile;
            RlogTelemetry.LIVE_SERVER = savedLive;
        }
    }
}
