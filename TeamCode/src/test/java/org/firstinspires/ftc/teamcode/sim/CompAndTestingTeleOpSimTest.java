package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.opmode.GamepadScript;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.function.IntConsumer;

/**
 * The battery savers end to end: the Comp TeleOp and the V3 Testing TeleOp, unchanged, collecting
 * pollen whose loads give the robot's measured readings (V2Constants, "Saving the battery").
 */
class CompAndTestingTeleOpSimTest {

    private static final String COMP = "org.firstinspires.ftc.teamcode.teleop.V2TeleOp";
    private static final String TESTING = "org.firstinspires.ftc.teamcode.teleop.V3TestingTeleOp";

    @AfterEach
    void clear() {
        OpMode.blackboard.clear();
    }

    /** One ACTIVE loop's commands: transfer, intake and shooter target speed reached, biggest drive power. */
    private static final class Tick {
        double transfer, intake, rpm, drive;
    }

    private static List<Tick> run(String opMode, BioHorsV2Sim sim, int ticks, GamepadScript pads, IntConsumer world) {
        V2TeleOpSimTest.startAt(sim, -40.0, -40.0, 0.0);
        List<Tick> out = new ArrayList<>();
        OpModePhase[] phase = {OpModePhase.INIT};
        OpModeRunner.forTeamClass(opMode, sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .keepBlackboard(true).initLoopTicks(25).activeTicks(ticks)
                .gamepads((p, t, g1, g2) -> {
                    phase[0] = p;
                    if (p == OpModePhase.ACTIVE) world.accept(t);
                    pads.apply(p, t, g1, g2);
                })
                .eachTick(dt -> {
                    sim.step(dt);
                    if (phase[0] != OpModePhase.ACTIVE) return;
                    Tick k = new Tick();
                    k.transfer = sim.transfer.getPower();
                    k.intake = sim.intake.getPower();
                    k.rpm = sim.shooterRpm();
                    for (DcMotor m : sim.driveMotors) k.drive = Math.max(k.drive, Math.abs(m.getPower()));
                    out.add(k);
                }).run();
        return out;
    }

    /** Loads that make the sim's motors read what the robot's did with n aboard: the transfer's share of
     *  its empty speed per volt (the sim's free speed is 2800 at any voltage), and the intake's amps. */
    private static void aboard(BioHorsV2Sim sim, int n) {
        double[] fraction = {1.0, 0.79, 0.64, 0.62};
        double[] intakeAmps = {0.94, 0.95, 0.98, 1.54};
        sim.setTransferLoad(1.0 - fraction[n] * V2Constants.TRANSFER_EMPTY_TICKS_PER_S_PER_VOLT * 12.0 / 2800.0);
        double perLoad = BioHorsV2Sim.steadyIntakeAmps(0.5) - BioHorsV2Sim.steadyIntakeAmps(0.0);
        sim.setIntakeLoad(0.5 * (intakeAmps[n] - BioHorsV2Sim.steadyIntakeAmps(0.0)) / perLoad);
    }

    /** Both teleops: 1 aboard full power, 2 aboard 20 %, 3 aboard off, the intake running throughout. */
    @Test
    void theTransferEasesOffAsPollenStackUpInBothTeleops() {
        for (String opMode : new String[] {COMP, TESTING}) {
            BioHorsV2Sim sim = new BioHorsV2Sim();
            List<Tick> s = run(opMode, sim, 400, (p, t, g1, g2) -> g1.right_trigger = p == OpModePhase.ACTIVE ? 1f : 0f,
                    t -> aboard(sim, Math.min(3, t / 100)));
            assertEquals(1.0, s.get(95).transfer, 1e-9, opMode + ": empty");
            assertEquals(1.0, s.get(195).transfer, 1e-9, opMode + ": 1 aboard");
            assertEquals(0.2, s.get(295).transfer, 1e-9, opMode + ": 2 aboard");
            assertEquals(0.0, s.get(395).transfer, 1e-9, opMode + ": 3 aboard");
            for (int i = 10; i < 400; i++) assertEquals(1.0, s.get(i).intake, 1e-9, opMode + ": the intake keeps taking pollen, tick " + i);
        }
    }

    /** With 3 aboard and the transfer off, Y still feeds the volley at its full power. */
    @Test
    void theVolleyFeedsInFullAfterTheTransferStopped() {
        for (String opMode : new String[] {COMP, TESTING}) {
            BioHorsV2Sim sim = new BioHorsV2Sim();
            List<Tick> s = run(opMode, sim, 700, (p, t, g1, g2) -> {
                if (p != OpModePhase.ACTIVE) return;
                g1.right_trigger = t < 250 ? 1f : 0f;
                g1.y = t >= 260 && t < 263;
            }, t -> aboard(sim, t < 125 ? 2 : 3));
            assertEquals(0.0, s.get(245).transfer, 1e-9, opMode + ": 3 aboard, the transfer is off");
            double feed = 0.0;
            for (int i = 260; i < 700; i++) feed = Math.max(feed, s.get(i).transfer);
            assertEquals(V2Constants.TRANSFER_FEED_POWER, feed, 1e-9, opMode + ": the volley feeds");
        }
    }

    /** Practice only: the wheels coast, the drive is capped, and pollen aboard does not spin the shooter up. */
    @Test
    void onlyTheTestingTeleOpCoastsCapsTheDriveAndIdlesTheShooter() {
        for (String opMode : new String[] {COMP, TESTING}) {
            boolean testing = opMode.equals(TESTING);
            BioHorsV2Sim sim = new BioHorsV2Sim();
            List<Tick> s = run(opMode, sim, 700, (p, t, g1, g2) -> {
                if (p != OpModePhase.ACTIVE) return;
                g1.right_trigger = t < 60 ? 1f : 0f;
                g1.left_stick_y = t >= 60 && t < 80 ? -1f : 0f;
                g1.y = t >= 300 && t < 303;
            }, t -> aboard(sim, 2));
            for (DcMotor m : sim.driveMotors) {
                assertEquals(testing ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE,
                        m.getZeroPowerBehavior(), opMode);
            }
            assertEquals(testing ? V2Constants.PRACTICE_DRIVE_SCALE : 1.0, s.get(75).drive, 0.01, opMode + ": full stick");
            assertEquals(testing ? V2TeleOpSimTest.IDLE_RPM : V2TeleOpSimTest.FULL_RPM, s.get(299).rpm, 150,
                    opMode + ": pollen aboard, nobody shooting");
            double peak = 0.0;
            for (int i = 300; i < 600; i++) peak = Math.max(peak, s.get(i).rpm);
            assertTrue(peak > V2TeleOpSimTest.FULL_RPM - 150, opMode + ": Y spins it up to shoot, peak " + peak);
        }
    }
}
