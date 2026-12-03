package org.firstinspires.ftc.teamcode.tuning.autotune;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.ShooterController;

/** FtcAutoTune on the nectar shooter. See {@link ShooterAutoTuneOpMode}. */
// Hidden from the Driver Station: written for the V1 robot (V1 hardware names), it cannot run on V2.
@Disabled
@TeleOp(name = "AutoTune Nectar Shooter", group = "Tuning")
public class NectarShooterAutoTune extends ShooterAutoTuneOpMode {

    @Override
    String label() {
        return "Nectar";
    }

    @Override
    String field() {
        return "NECTAR_SHOOTER";
    }

    @Override
    String motorName() {
        return MechanismConstants.NECTAR_SHOOTER_NAME;
    }

    @Override
    DcMotorSimple.Direction direction() {
        return MechanismConstants.NECTAR_SHOOTER_DIRECTION;
    }

    @Override
    ShooterController.Config config() {
        return MechanismConstants.NECTAR_SHOOTER;
    }
}
