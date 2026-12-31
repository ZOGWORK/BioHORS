package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.horizon36596.simloop.opmode.GamepadScript;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * The Regression TeleOp, unchanged, on the V2 sim at (-40, -40), 41.2 in from the cell: gamepad1's dpad
 * and bumpers set the speed and the hood, dpad up saves the point, the left trigger aims the chassis, and the
 * turret stays forward. Steps and speeds are written out here, not read from the code.
 */
class RegressionTeleOpSimTest {

    private static final String OP_MODE = "org.firstinspires.ftc.teamcode.teleop.RegressionTeleOp";

    @AfterEach
    void clear() {
        OpMode.blackboard.clear();
    }

    /** Per ACTIVE tick: hood servo, turret servo, intake, transfer, true shooter rpm, gate, biggest wheel power, degrees off the cell. */
    private static List<double[]> run(int active, List<String> screens, GamepadScript pads) {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        V2TeleOpSimTest.startAt(sim, -40.0, -40.0, 0.0);
        List<double[]> t = new ArrayList<>();
        OpModeRunResult result = OpModeRunner.forTeamClass(OP_MODE, sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .keepBlackboard(true).initLoopTicks(5).activeTicks(active)
                .gamepads((p, k, g1, g2) -> {
                    if (p == OpModePhase.ACTIVE) pads.apply(p, k, g1, g2);
                })
                .eachTick(dt -> {
                    sim.step(dt);
                    double drive = 0.0;
                    for (com.qualcomm.robotcore.hardware.DcMotor m : sim.driveMotors) drive = Math.max(drive, Math.abs(m.getPower()));
                    // RED's south cell (SPEC -12.75, -9.264), 6 in toward its opening.
                    double cellErrorDeg = Math.toDegrees(Math.IEEEremainder(Math.atan2(-15.264 - sim.drivePlant.getY(),
                            -12.75 - sim.drivePlant.getX()) - sim.drivePlant.getHeading(), 2 * Math.PI));
                    t.add(new double[] {sim.hood.getPosition(), sim.turretServo.getPosition(), sim.intake.getPower(),
                            sim.transfer.getPower(), sim.shooterRpm(), sim.gate.getPosition(), drive, cellErrorDeg});
                })
                .run();
        for (List<String> s : result.telemetry().transmissions()) screens.add(String.join("\n", s));
        return t.subList(t.size() - active, t.size());
    }

    @Test
    void theDpadAndBumpersSetTheShotAndDpadUpSavesIt() {
        List<String> screens = new ArrayList<>();
        List<double[]> t = run(400, screens, (p, k, g1, g2) -> {
            g1.dpad_right = k == 20 || k == 30 || k == 40;   // 3150 + 60
            g1.dpad_left = k == 50;                          // - 20 = 3190
            g1.right_bumper = k == 60 || k == 70;            // 0 + 0.010
            g1.left_bumper = k == 80;                        // - 0.005
            g1.dpad_up = k == 120;
            g1.y = k == 150;                                 // a volley: full speed
        });
        assertEquals(0.010, t.get(78)[0], 1e-9, "two right bumper presses");
        assertEquals(0.005, t.get(110)[0], 1e-9, "a left bumper press takes one back");
        assertEquals(0.5, t.get(110)[1], 1e-9, "gamepad1's bumpers leave the turret forward");
        String last = screens.get(screens.size() - 1);
        assertTrue(last.contains("1) 41.2 in: 3190 rpm, hood 0.005"), "the saved point: " + last);
        double rpmFiring = Double.NaN;   // at the volley's end
        for (double[] s : t) if (s[5] == 0.72) rpmFiring = s[4];
        assertEquals(3190, rpmFiring, 60, "the volley ran at the driver's speed, not the distance's 3080");
    }

    /** At the servo's end (0) the left bumper does nothing; the right bumper stops at 0.05. */
    @Test
    void theHoodStaysWithinItsReach() {
        List<double[]> t = run(200, new ArrayList<>(), (p, k, g1, g2) -> {
            g1.left_bumper = k < 40 && k % 4 == 0;
            g1.right_bumper = k >= 60 && k < 160 && k % 4 == 0;   // 25 presses, 0.125 of steps
        });
        assertEquals(0.0, t.get(55)[0], 1e-9, "never past the servo's end");
        assertEquals(0.05, t.get(199)[0], 1e-9, "stops at its reach");
    }

    /** Held in MANUAL, the left trigger turns the robot to the cell, as in the Comp TeleOp, and never outtakes. */
    @Test
    void theLeftTriggerTurnsTheRobotToTheCellAndDoesNotOuttake() {
        List<double[]> t = run(250, new ArrayList<>(), (p, k, g1, g2) -> g1.left_trigger = k >= 20 ? 1f : 0f);
        assertTrue(Math.abs(t.get(15)[7]) > 40, "facing away from it at first: " + t.get(15)[7]);
        assertEquals(0.0, t.get(245)[7], 3.0, "facing its aim point after holding the trigger");
        for (int k = 0; k < 248; k++) {
            assertTrue(t.get(k)[2] >= 0.0 && t.get(k)[3] >= 0.0, "never outtakes, tick " + k);
        }
    }
}
