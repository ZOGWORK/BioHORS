package org.firstinspires.ftc.teamcode.tuning.autotune;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.ShooterController;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

/**
 * FtcAutoTune on the V2 robot's one shooter (`shooter`, V2Constants.SHOOTER_DIRECTION). V2 runs it
 * with V1's pollen shooter settings (MechanismConstants.POLLEN_SHOOTER, as BioHorsV2Robot does), so
 * the printed lines paste into MechanismConstants.POLLEN_SHOOTER. See {@link ShooterAutoTuneOpMode}:
 * INIT, then START, and it runs the relay test and the feedforward sweep on its own.
 */
@TeleOp(name = "V2 AutoTune Shooter", group = "Tuning")
public class V2ShooterAutoTune extends ShooterAutoTuneOpMode {

    @Override
    String label() {
        return "V2";
    }

    @Override
    String field() {
        return "POLLEN_SHOOTER";
    }

    @Override
    String motorName() {
        return V2Constants.SHOOTER_NAME;
    }

    @Override
    DcMotorSimple.Direction direction() {
        return V2Constants.SHOOTER_DIRECTION;
    }

    @Override
    ShooterController.Config config() {
        return MechanismConstants.POLLEN_SHOOTER;
    }
}
