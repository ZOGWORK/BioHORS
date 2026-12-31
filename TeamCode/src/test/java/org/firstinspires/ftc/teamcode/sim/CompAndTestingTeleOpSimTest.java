package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.loop.RunResult;
import org.horizon36596.simloop.opmode.GamepadScript;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.psilynx.psikit.core.Logger;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import java.util.function.IntConsumer;

/**
 * The transfer and the battery savers end to end: the Comp TeleOp and the V3 Testing TeleOp, unchanged, collecting
 * pollen whose loads give the robot's measured readings (V2Constants, "Saving the battery").
 */
class CompAndTestingTeleOpSimTest {

    private static final String COMP = "org.firstinspires.ftc.teamcode.teleop.V2TeleOp";
    private static final String TESTING = "org.firstinspires.ftc.teamcode.teleop.V3TestingTeleOp";

    @AfterEach
    void clear() {
        OpMode.blackboard.clear();
    }

    /** One ACTIVE loop, read back from the saved log: transfer and intake power, shooter rpm, biggest wheel power. */
    private static final class Tick {
        double transfer, intake, gate, rpm, drive, cellErrorDeg;
    }

    private static List<Tick> run(String name, String opMode, BioHorsV2Sim sim, int ticks, GamepadScript pads,
                                  IntConsumer world) throws IOException {
        V2TeleOpSimTest.startAt(sim, -40.0, -40.0, 0.0);
        Path rlog = Paths.get("build", "sim", name + (opMode.equals(COMP) ? "-comp" : opMode.equals(TESTING) ? "-testing" : "-configured") + ".rlog");
        Files.createDirectories(rlog.getParent());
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
                    double drive = 0.0;
                    for (DcMotor m : sim.driveMotors) drive = Math.max(drive, Math.abs(m.getPower()));
                    double toCell = Math.atan2(-15.264 - sim.drivePlant.getY(), -12.75 - sim.drivePlant.getX());   // RED's south cell (SPEC -9.264), 6 in toward its opening
                    Logger.recordOutput("Test/active", phase[0] == OpModePhase.ACTIVE ? 1.0 : 0.0);
                    Logger.recordOutput("Test/transferPower", sim.transfer.getPower());
                    Logger.recordOutput("Test/intakePower", sim.intake.getPower());
                    Logger.recordOutput("Test/gate", sim.gate.getPosition());
                    Logger.recordOutput("Test/shooterRpm", sim.shooterRpm());
                    Logger.recordOutput("Test/maxWheelPower", drive);
                    Logger.recordOutput("Test/cellErrorDeg", Math.toDegrees(
                            Math.IEEEremainder(toCell - sim.drivePlant.getHeading(), 2 * Math.PI)));
                }).runLogged(BioHorsSim.ROBOT_CONFIG, rlog);

        RunResult log = RunResult.fromRlog(name, rlog, ticks);
        List<Double> active = log.metric("RealOutputs/Test/active");
        List<Double> transfer = log.metric("RealOutputs/Test/transferPower");
        List<Double> intake = log.metric("RealOutputs/Test/intakePower");
        List<Double> gate = log.metric("RealOutputs/Test/gate");
        List<Double> rpm = log.metric("RealOutputs/Test/shooterRpm");
        List<Double> drive = log.metric("RealOutputs/Test/maxWheelPower");
        List<Double> cellError = log.metric("RealOutputs/Test/cellErrorDeg");
        List<Tick> out = new ArrayList<>();
        for (int i = 0; i < active.size(); i++) {
            if (active.get(i) < 0.5) continue;
            Tick k = new Tick();
            k.transfer = transfer.get(i);
            k.intake = intake.get(i);
            k.gate = gate.get(i);
            k.rpm = rpm.get(i);
            k.drive = drive.get(i);
            k.cellErrorDeg = cellError.get(i);
            out.add(k);
        }
        assertEquals(ticks, out.size(), "every ACTIVE loop is in the log");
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

    /** As the robot runs it: held on intake, the transfer never eases off or stops, however many are aboard. */
    @Test
    void theTransferNeverStopsWhileCollectingInBothTeleops() throws IOException {
        for (String opMode : new String[] {COMP, TESTING}) {
            BioHorsV2Sim sim = new BioHorsV2Sim();
            List<Tick> s = run("transfer-keeps-running", opMode, sim, 500, (p, t, g1, g2) -> g1.right_trigger = p == OpModePhase.ACTIVE ? 1f : 0f,
                    t -> aboard(sim, Math.min(3, t / 100)));
            for (int i = 10; i < 500; i++) assertEquals(1.0, s.get(i).transfer, 1e-9, opMode + ": the transfer, tick " + i);
        }
    }

    /** The saver on (off on the robot): 1 aboard full power, 2 aboard 20 %, 3 aboard off, the intake running throughout. */
    @Test
    void withTheSaverOnTheTransferEasesOffAsPollenStackUp() throws IOException {
        OpMode.blackboard.put(ConfiguredV2TeleOp.TRANSFER_SAVER, true);
        BioHorsV2Sim sim = new BioHorsV2Sim();
        List<Tick> s = run("transfer-saver", ConfiguredV2TeleOp.CLASS, sim, 400, (p, t, g1, g2) -> g1.right_trigger = p == OpModePhase.ACTIVE ? 1f : 0f,
                t -> aboard(sim, Math.min(3, t / 100)));
        assertEquals(1.0, s.get(95).transfer, 1e-9, "empty");
        assertEquals(1.0, s.get(195).transfer, 1e-9, "1 aboard");
        assertEquals(0.2, s.get(295).transfer, 1e-9, "2 aboard");
        assertEquals(0.0, s.get(395).transfer, 1e-9, "3 aboard");
        for (int i = 10; i < 400; i++) assertEquals(1.0, s.get(i).intake, 1e-9, "the intake keeps taking pollen, tick " + i);
    }

    /** The saver on, 3 aboard and the transfer off: Y still feeds the volley at its full power. */
    @Test
    void withTheSaverOnTheVolleyFeedsInFullAfterTheTransferStopped() throws IOException {
        OpMode.blackboard.put(ConfiguredV2TeleOp.TRANSFER_SAVER, true);
        BioHorsV2Sim sim = new BioHorsV2Sim();
        List<Tick> s = run("transfer-saver-volley", ConfiguredV2TeleOp.CLASS, sim, 700, (p, t, g1, g2) -> {
            if (p != OpModePhase.ACTIVE) return;
            g1.right_trigger = t < 250 ? 1f : 0f;
            g1.y = t >= 260 && t < 263;
        }, t -> aboard(sim, t < 125 ? 2 : 3));
        assertEquals(0.0, s.get(245).transfer, 1e-9, "3 aboard, the transfer is off");
        double feed = 0.0;
        for (int i = 260; i < 700; i++) feed = Math.max(feed, s.get(i).transfer);
        assertEquals(1.0, feed, 1e-9, "the volley feeds, at full power for its last pollen");
    }

    /** Practice: the left trigger outtakes at once. Comp: not before it is held 1.5 s. */
    @Test
    void onlyTheTestingTeleOpOuttakesAtOnce() throws IOException {
        for (String opMode : new String[] {COMP, TESTING}) {
            boolean testing = opMode.equals(TESTING);
            BioHorsV2Sim sim = new BioHorsV2Sim();
            List<Tick> s = run("practice-outtake", opMode, sim, 200,
                    (p, t, g1, g2) -> g1.left_trigger = p == OpModePhase.ACTIVE && t >= 20 && t < 170 ? 1f : 0f, t -> { });
            for (int i = 0; i < 18; i++) assertTrue(s.get(i).intake >= 0.0, opMode + ": not pulled yet, tick " + i);
            for (int i = 22; i < 91; i++) {
                assertEquals(testing, s.get(i).intake < 0.0 && s.get(i).transfer < 0.0, opMode + ": outtaking, tick " + i);
            }
            for (int i = 99; i < 168; i++) {
                assertTrue(s.get(i).intake < 0.0 && s.get(i).transfer < 0.0, opMode + ": held over 1.5 s, tick " + i);
            }
            for (int i = 173; i < 200; i++) assertTrue(s.get(i).intake >= 0.0, opMode + ": let go, tick " + i);
        }
    }

    /** Practice: B on either gamepad opens the gate and B again shuts it. Comp: B does nothing. */
    @Test
    void onlyTheTestingTeleOpTogglesTheGateOnB() throws IOException {
        for (String opMode : new String[] {COMP, TESTING}) {
            double open = opMode.equals(TESTING) ? V2Constants.GATE_OPEN : V2Constants.GATE_CLOSED;
            BioHorsV2Sim sim = new BioHorsV2Sim();
            List<Tick> s = run("practice-gate", opMode, sim, 200, (p, t, g1, g2) -> {
                if (p != OpModePhase.ACTIVE) return;
                g1.b = (t >= 20 && t < 23) || (t >= 60 && t < 63);
                g2.b = (t >= 100 && t < 103) || (t >= 140 && t < 143);
            }, t -> { });
            assertEquals(V2Constants.GATE_CLOSED, s.get(15).gate, 1e-9, opMode + ": shut at first");
            assertEquals(open, s.get(50).gate, 1e-9, opMode + ": gamepad1's B");
            assertEquals(V2Constants.GATE_CLOSED, s.get(90).gate, 1e-9, opMode + ": gamepad1's B again");
            assertEquals(open, s.get(130).gate, 1e-9, opMode + ": gamepad2's B");
            assertEquals(V2Constants.GATE_CLOSED, s.get(170).gate, 1e-9, opMode + ": gamepad2's B again");
        }
    }

    /** Practice only: the wheels coast, the drive is capped, and pollen aboard does not spin the shooter up. */
    @Test
    void onlyTheTestingTeleOpCoastsCapsTheDriveAndIdlesTheShooter() throws IOException {
        for (String opMode : new String[] {COMP, TESTING}) {
            boolean testing = opMode.equals(TESTING);
            BioHorsV2Sim sim = new BioHorsV2Sim();
            List<Tick> s = run("practice-limits", opMode, sim, 700, (p, t, g1, g2) -> {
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

    /** MANUAL's chassis aim, driving flat out while it turns: practice holds the wheels to the cap, turn
     *  included, and still ends up facing the cell. */
    @Test
    void thePracticeCapHoldsWhileTheChassisAims() throws IOException {
        for (String opMode : new String[] {COMP, TESTING}) {
            boolean testing = opMode.equals(TESTING);
            BioHorsV2Sim sim = new BioHorsV2Sim();
            List<Tick> s = run("practice-chassis-aim", opMode, sim, 300, (p, t, g1, g2) -> {
                if (p != OpModePhase.ACTIVE) return;
                g1.x = V2TeleOpSimTest.doubleTap(t, 20);
                g1.left_trigger = t >= 60 ? 1f : 0f;
                g1.left_stick_y = t >= 60 && t < 85 ? -1f : 0f;
            }, t -> { });
            double peak = 0.0;
            for (int i = 60; i < 300; i++) peak = Math.max(peak, s.get(i).drive);
            assertEquals(testing ? V2Constants.PRACTICE_DRIVE_SCALE : 1.0, peak, 0.01, opMode + ": the hardest-driven wheel");
            assertTrue(Math.abs(s.get(59).cellErrorDeg) > 30.0, opMode + ": starts off the cell, " + s.get(59).cellErrorDeg);
            assertEquals(0.0, s.get(299).cellErrorDeg, 5.0, opMode + ": ends facing the cell");
        }
    }
}
