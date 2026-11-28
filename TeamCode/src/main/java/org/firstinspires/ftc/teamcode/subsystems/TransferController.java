package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * The V2 transfer motor: the stages after the intake's two, up to the shooter. Running it while the
 * flywheel spins is what fires.
 */
public class TransferController {

    private final DcMotor motor;
    private double power;

    public TransferController(DcMotor motor) {
        this.motor = motor;
    }

    /** Feed pollen into the shooter. */
    public void feed() {
        setPower(V2Constants.TRANSFER_FEED_POWER);
    }

    public void stop() {
        setPower(0.0);
    }

    /** + = toward the shooter. */
    public void setPower(double power) {
        if (power == this.power) return;   // skip a repeat hub write
        this.power = power;
        motor.setPower(power);
    }

    public double getPower() {
        return power;
    }
}
