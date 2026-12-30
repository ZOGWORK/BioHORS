package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Protects the turret's Axon (the team, 2026-12-30): its position wire, on an analog port, says where the
 * servo really is ({@code Servo.getPosition()} only repeats what it was last sent). {@link TurretController}
 * cuts the servo's signal when it is not where it should be: jammed, or turning by itself.
 *
 * Off until the configuration has V2Constants.TURRET_SENSE_NAME AND the wire is calibrated on this servo
 * (Turret Mesh prints both numbers, docs/TUNING.md 8g).
 */
public final class TurretGuard {

    private final AnalogInput wire;   // null: not in the configuration
    private boolean enabled = true;
    private double hardS, stallS;

    public TurretGuard(AnalogInput wire) {
        this.wire = wire;
    }

    /** With the configuration's position wire, if it has one. */
    public static TurretGuard fromConfig(HardwareMap hardwareMap) {
        try {
            return new TurretGuard(hardwareMap.get(AnalogInput.class, V2Constants.TURRET_SENSE_NAME));
        } catch (Exception notInTheConfiguration) {
            return new TurretGuard(null);
        }
    }

    /** Off for the rest of this OpMode (Turret Mesh, to calibrate a new servo). */
    public void switchOff() {
        enabled = false;
    }

    /** Wired, calibrated and switched on. */
    public boolean active() {
        return enabled && V2Constants.TURRET_JAM_GUARD_ENABLED && wire != null
                && !Double.isNaN(V2Constants.TURRET_SENSE_FORWARD_VOLTS)
                && !Double.isNaN(V2Constants.TURRET_SENSE_DEG_PER_VOLT);
    }

    /** The wire's voltage; NaN with no wire in the configuration. */
    public double volts() {
        return wire == null ? Double.NaN : wire.getVoltage();
    }

    /** Where the turret really is, degrees; NaN when not active, or outside where a turret can be (the
     *  wire is off, or the servo is turning past its limits). */
    public double measuredDeg() {
        if (!active()) return Double.NaN;
        double deg = (volts() - V2Constants.TURRET_SENSE_FORWARD_VOLTS) * V2Constants.TURRET_SENSE_DEG_PER_VOLT;
        boolean possible = deg >= TurretController.minDeg() - V2Constants.TURRET_SENSE_MARGIN_DEG
                && deg <= TurretController.maxDeg() + V2Constants.TURRET_SENSE_MARGIN_DEG;
        return possible ? deg : Double.NaN;
    }

    /**
     * One loop. True when the servo must be let go: far off for TURRET_JAM_S, or a little off for
     * TURRET_STALL_S. The time counts down again while it is where it should be, not straight to zero:
     * a servo spinning by itself passes the right angle once a turn. No reading changes nothing.
     */
    boolean update(double expectedDeg, double measuredDeg, double dt) {
        if (Double.isNaN(measuredDeg) || !(dt > 0.0)) return false;
        dt = Math.min(dt, MotionProfile.MAX_STEP_S);   // a hiccup in the loop is not a jam
        double off = Math.abs(measuredDeg - expectedDeg);
        hardS = Math.max(0.0, hardS + (off > V2Constants.TURRET_JAM_DEG ? dt : -dt));
        stallS = Math.max(0.0, stallS + (off > V2Constants.TURRET_STALL_DEG ? dt : -dt));
        return hardS >= V2Constants.TURRET_JAM_S || stallS >= V2Constants.TURRET_STALL_S;
    }

    /** Start timing afresh. */
    void reset() {
        hardS = 0.0;
        stallS = 0.0;
    }

    /**
     * The two calibration numbers {forward volts, degrees per volt} from the voltage at three angles.
     * Null when they are not on one straight line (within TURRET_SENSE_FIT_DEG at forward) or the voltage hardly
     * changes: the wire is off, the servo did not get there, or the voltage wraps round inside the travel.
     */
    public static double[] calibrate(double rightDeg, double rightVolts, double forwardVolts,
                                     double leftDeg, double leftVolts) {
        double change = leftVolts - rightVolts;
        if (!(Math.abs(change) >= 0.5)) return null;
        double degPerVolt = (leftDeg - rightDeg) / change;
        double forwardSaysDeg = rightDeg + (forwardVolts - rightVolts) * degPerVolt;
        if (!(Math.abs(forwardSaysDeg) <= V2Constants.TURRET_SENSE_FIT_DEG)) return null;
        return new double[] {rightVolts - rightDeg / degPerVolt, degPerVolt};
    }
}
