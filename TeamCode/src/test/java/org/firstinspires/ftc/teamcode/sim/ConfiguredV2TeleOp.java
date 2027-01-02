package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.teleop.V2TeleOp;
import org.firstinspires.ftc.teamcode.teleop.VolleySequence;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;
import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.vision.HiveCamera;
import org.firstinspires.ftc.teamcode.vision.HiveSighting;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Supplier;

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
    /** V2Constants.SHOT_TABLE_ENABLED for this run (off on the robot until the hood is fitted). */
    static final String SHOT_TABLE = "sim.v2.shotTableEnabled";
    /** V2Constants.SHOT_MAP_ENABLED for this run (the Shot Lab's table; OFF on the robot). */
    static final String SHOT_MAP = "sim.v2.shotMapEnabled";
    /** The shot map's text for this run, as the robot would read it from its file (V2TeleOp.SHOT_MAP_TEXT_KEY). */
    static final String SHOT_MAP_TEXT = "biohors.shotMapText";   // V2TeleOp.SHOT_MAP_TEXT_KEY
    /** V2Constants.SHOOTER_TWO_MOTORS for this run (on, on the robot). */
    static final String TWO_MOTORS = "sim.v2.shooterTwoMotors";
    /** V2Constants.BALL_PROBE_AT_PLAY for this run (off on the robot). */
    static final String PROBE_AT_PLAY = "sim.v2.ballProbeAtPlay";
    /** V2Constants.TRANSFER_SAVER_ENABLED for this run (off on the robot). */
    static final String TRANSFER_SAVER = "sim.v2.transferSaver";
    /** V2Constants.SHOOTER_ALWAYS_FULL for this run (on on the robot). */
    static final String ALWAYS_FULL = "sim.v2.shooterAlwaysFull";
    /** V2Constants.TURRET_AIM_THROUGH_POSE_FAULT for this run (on on the robot). */
    static final String AIM_THROUGH_FAULT = "sim.v2.turretAimThroughPoseFault";
    /** V2Constants.POSE_CHECK_OFF_FIELD for this run (off on the robot). */
    static final String CHECK_OFF_FIELD = "sim.v2.poseCheckOffField";
    /** VolleySequence.BOOST_RPM_PER_SHOT for this run. */
    static final String VOLLEY_BOOST_RPM = "sim.v2.volleyBoostRpm";
    /** V2Constants.GATE_TOGGLE_ON_B for this run (off on the robot). */
    static final String GATE_ON_B = "sim.v2.gateToggleOnB";
    /** {V2Constants.TURRET_SENSE_FORWARD_VOLTS, TURRET_SENSE_DEG_PER_VOLT} for this run (not calibrated yet). */
    static final String TURRET_SENSE = "sim.v2.turretSense";
    /** True: the hood as designed (DesignedHood), not the robot's own fixed one. */
    static final String DESIGNED_HOOD = "sim.v2.designedHood";
    /** The match log's folder and file (RlogTelemetry); with them set, the teleop logs there, live server off. */
    static final String LOG_DIR = "sim.v2.logDir";
    static final String LOG_FILE = "sim.v2.logFile";
    /** Put here at the start: a setter for this OpMode's own V2Constants.FLOWER_BAR_DOWN, so a test
     *  can change it mid-run the way Panels does on the robot. */
    static final String SET_BAR_DOWN = "sim.v2.setFlowerBarDown";

    /** V2Constants.HIVE_CAMERA_ENABLED for this run (off on the robot until the camera is mounted). */
    static final String HIVE_ENABLED = "sim.v2.hiveCameraEnabled";
    /** The fake hive camera: a Supplier of the sightings that have arrived, each as plain numbers
     *  (HiveCameraSim's layout), because this class loader has its own HiveSighting. Without one, the
     *  teleop builds its real WebcamHiveCamera. */
    static final String HIVE_CAMERA = "sim.v2.hiveCamera";

    /** True: this run is the Camera TeleOp (V2TeleOp.cameraAim). */
    static final String CAMERA_AIM = "sim.v2.cameraAim";

    @Override
    protected boolean cameraAim() {
        return Boolean.TRUE.equals(blackboard.get(CAMERA_AIM));
    }

    @Override
    protected HiveCamera createHiveCamera() {
        if (!blackboard.containsKey(HIVE_CAMERA)) return super.createHiveCamera();
        @SuppressWarnings("unchecked")
        Supplier<List<double[]>> frames = (Supplier<List<double[]>>) blackboard.get(HIVE_CAMERA);
        return new HiveCamera() {
            @Override public List<HiveSighting> fresh() {
                List<HiveSighting> out = new ArrayList<>();
                for (double[] s : frames.get()) out.add(sighting(s));
                return out;
            }
            @Override public boolean working() { return true; }
            @Override public String status() { return "sim"; }
            @Override public void close() { }
        };
    }

    /** {alliance, cell, tags, x, y, z, the 9 rotation numbers, age}. */
    static HiveSighting sighting(double[] s) {
        return new HiveSighting(Alliance.values()[(int) s[0]], FieldTargets.Cell.values()[(int) s[1]], (int) s[2],
                s[3], s[4], s[5], Arrays.copyOfRange(s, 6, 15), s[15]);
    }

    @Override
    public void runOpMode() {
        double savedEmpty = V2Constants.INTAKE_EMPTY_AMPS;
        double savedFull = V2Constants.INTAKE_FULL_AMPS;
        double savedBall = V2Constants.BALL_GROUND_SPEED_IN_PER_S;
        String savedDir = RlogTelemetry.DIR, savedFile = RlogTelemetry.FILE_NAME;
        boolean savedLive = RlogTelemetry.LIVE_SERVER;
        boolean savedHood = V2Constants.HOOD_ENABLED;
        boolean savedTwo = V2Constants.SHOOTER_TWO_MOTORS;
        boolean savedTable = V2Constants.SHOT_TABLE_ENABLED;
        boolean savedMap = V2Constants.SHOT_MAP_ENABLED;
        boolean savedProbe = V2Constants.BALL_PROBE_AT_PLAY;
        boolean savedSaver = V2Constants.TRANSFER_SAVER_ENABLED;
        boolean savedAlwaysFull = V2Constants.SHOOTER_ALWAYS_FULL;
        boolean savedAimThrough = V2Constants.TURRET_AIM_THROUGH_POSE_FAULT;
        boolean savedCheckOffField = V2Constants.POSE_CHECK_OFF_FIELD;
        double savedBoost = VolleySequence.BOOST_RPM_PER_SHOT;
        boolean savedGateOnB = V2Constants.GATE_TOGGLE_ON_B;
        double savedVolts = V2Constants.TURRET_SENSE_FORWARD_VOLTS, savedPerVolt = V2Constants.TURRET_SENSE_DEG_PER_VOLT;
        Runnable robotsHood = Boolean.TRUE.equals(blackboard.get(DESIGNED_HOOD)) ? DesignedHood.set() : () -> { };
        boolean savedHive = V2Constants.HIVE_CAMERA_ENABLED;
        double savedBarDown = V2Constants.FLOWER_BAR_DOWN;
        blackboard.put(SET_BAR_DOWN, (java.util.function.DoubleConsumer) v -> V2Constants.FLOWER_BAR_DOWN = v);
        blackboard.put(ConfiguredShooterLiveTuning.TYPE, ConfiguredShooterLiveTuning.TYPING);
        try {
            if (blackboard.containsKey(TURRET_SENSE)) {
                double[] sense = (double[]) blackboard.get(TURRET_SENSE);
                V2Constants.TURRET_SENSE_FORWARD_VOLTS = sense[0];
                V2Constants.TURRET_SENSE_DEG_PER_VOLT = sense[1];
            }
            if (blackboard.containsKey(HIVE_ENABLED)) V2Constants.HIVE_CAMERA_ENABLED = (Boolean) blackboard.get(HIVE_ENABLED);
            if (blackboard.containsKey(VOLLEY_BOOST_RPM)) VolleySequence.BOOST_RPM_PER_SHOT = (Double) blackboard.get(VOLLEY_BOOST_RPM);
            if (blackboard.containsKey(GATE_ON_B)) V2Constants.GATE_TOGGLE_ON_B = (Boolean) blackboard.get(GATE_ON_B);
            if (blackboard.containsKey(CHECK_OFF_FIELD)) V2Constants.POSE_CHECK_OFF_FIELD = (Boolean) blackboard.get(CHECK_OFF_FIELD);
            if (blackboard.containsKey(AIM_THROUGH_FAULT)) V2Constants.TURRET_AIM_THROUGH_POSE_FAULT = (Boolean) blackboard.get(AIM_THROUGH_FAULT);
            if (blackboard.containsKey(ALWAYS_FULL)) V2Constants.SHOOTER_ALWAYS_FULL = (Boolean) blackboard.get(ALWAYS_FULL);
            if (blackboard.containsKey(TRANSFER_SAVER)) V2Constants.TRANSFER_SAVER_ENABLED = (Boolean) blackboard.get(TRANSFER_SAVER);
            if (blackboard.containsKey(PROBE_AT_PLAY)) V2Constants.BALL_PROBE_AT_PLAY = (Boolean) blackboard.get(PROBE_AT_PLAY);
            if (blackboard.containsKey(TWO_MOTORS)) V2Constants.SHOOTER_TWO_MOTORS = (Boolean) blackboard.get(TWO_MOTORS);
            if (blackboard.containsKey(SHOT_TABLE)) V2Constants.SHOT_TABLE_ENABLED = (Boolean) blackboard.get(SHOT_TABLE);
            if (blackboard.containsKey(SHOT_MAP)) V2Constants.SHOT_MAP_ENABLED = (Boolean) blackboard.get(SHOT_MAP);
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
            blackboard.remove(ConfiguredShooterLiveTuning.TYPE);
            V2Constants.FLOWER_BAR_DOWN = savedBarDown;
            V2Constants.TURRET_SENSE_FORWARD_VOLTS = savedVolts;
            V2Constants.TURRET_SENSE_DEG_PER_VOLT = savedPerVolt;
            robotsHood.run();
            V2Constants.HIVE_CAMERA_ENABLED = savedHive;
            V2Constants.HOOD_ENABLED = savedHood;
            V2Constants.SHOT_TABLE_ENABLED = savedTable;
            V2Constants.SHOT_MAP_ENABLED = savedMap;
            V2Constants.SHOOTER_TWO_MOTORS = savedTwo;
            V2Constants.BALL_PROBE_AT_PLAY = savedProbe;
            V2Constants.TRANSFER_SAVER_ENABLED = savedSaver;
            V2Constants.SHOOTER_ALWAYS_FULL = savedAlwaysFull;
            V2Constants.TURRET_AIM_THROUGH_POSE_FAULT = savedAimThrough;
            V2Constants.POSE_CHECK_OFF_FIELD = savedCheckOffField;
            VolleySequence.BOOST_RPM_PER_SHOT = savedBoost;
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
