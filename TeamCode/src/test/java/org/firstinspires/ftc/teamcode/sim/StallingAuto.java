package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.auto.V2AutoBase;
import org.firstinspires.ftc.teamcode.auto.V2AutoPoses;

/** For PracticeAutoTest: a routine that never ends, with the intake on and the flower bar down. */
public final class StallingAuto extends V2AutoBase {
    @Override
    protected Pose startPose() {
        return V2AutoPoses.START;
    }

    @Override
    protected Command routine() {
        return step("STALL", inOrder(intakeOn(), flowerBar(true), when(() -> false, intakeOff())));
    }
}
