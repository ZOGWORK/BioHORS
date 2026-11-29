package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.teleop.V2TeleOp;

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

    @Override
    public void runOpMode() {
        double savedEmpty = V2Constants.INTAKE_EMPTY_AMPS;
        double savedFull = V2Constants.INTAKE_FULL_AMPS;
        try {
            if (blackboard.containsKey(EMPTY_AMPS)) V2Constants.INTAKE_EMPTY_AMPS = (Double) blackboard.get(EMPTY_AMPS);
            if (blackboard.containsKey(FULL_AMPS)) V2Constants.INTAKE_FULL_AMPS = (Double) blackboard.get(FULL_AMPS);
            super.runOpMode();
        } finally {
            V2Constants.INTAKE_EMPTY_AMPS = savedEmpty;
            V2Constants.INTAKE_FULL_AMPS = savedFull;
        }
    }
}
