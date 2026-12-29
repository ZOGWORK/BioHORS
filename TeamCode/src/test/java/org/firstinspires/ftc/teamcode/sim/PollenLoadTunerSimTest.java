package org.firstinspires.ftc.teamcode.sim;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.horizon36596.simloop.loop.RunResult;
import org.psilynx.psikit.core.Logger;
import org.junit.jupiter.api.Test;
import java.nio.file.*;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class PollenLoadTunerSimTest {
    @Test void gamepad2AloneRunsACapture() throws Exception {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        Files.createDirectories(Paths.get("build", "sim"));
        Path dir = Files.createTempDirectory(Paths.get("build", "sim"), "pollen-gp2-").toAbsolutePath();
        OpMode.blackboard.put("pollen.testDir", dir.toString());
        try {
            double[] intakeAt = new double[1];
            org.horizon36596.simloop.opmode.OpModeRunResult result = OpModeRunner
                    .forTeamClass("org.firstinspires.ftc.teamcode.sim.ConfiguredPollenLoadTuner", sim.hardwareMap)
                    .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                    .initLoopTicks(5).activeTicks(250).keepBlackboard(true)
                    .gamepads((phase,t,g1,g2) -> {
                        if (phase == OpModePhase.ACTIVE) {
                            g2.a = t == 10;                                   // gamepad1 never pressed
                            if (t == 100) intakeAt[0] = sim.intake.getPower();
                        }
                    }).eachTick(sim::step).run();
            String screens = result.telemetry().transmissions().toString();
            assertTrue(intakeAt[0] > 0.5, "A on gamepad2 runs the intake: " + intakeAt[0]);
            assertTrue(screens.contains("Saved 0 pollen"), screens);
            assertTrue(screens.contains("PRESSED"), "the A indicator shows the press");
        } finally { OpMode.blackboard.clear(); Logger.reset(); }
    }

    @Test void skippedLoadsAreNotReportedAsAllRecorded() throws Exception {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        Files.createDirectories(Paths.get("build", "sim"));
        Path dir = Files.createTempDirectory(Paths.get("build", "sim"), "pollen-skip-").toAbsolutePath();
        OpMode.blackboard.put("pollen.testDir", dir.toString());
        try {
            // Save 0 (A at 10), dpad up three times to jump to 4, save 4 (A at 260).
            org.horizon36596.simloop.opmode.OpModeRunResult result = OpModeRunner
                    .forTeamClass("org.firstinspires.ftc.teamcode.sim.ConfiguredPollenLoadTuner", sim.hardwareMap)
                    .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                    .initLoopTicks(5).activeTicks(500).keepBlackboard(true)
                    .gamepads((phase,t,g1,g2) -> {
                        if (phase == OpModePhase.ACTIVE) {
                            g1.a = t == 10 || t == 260;
                            g1.dpad_up = t == 220 || t == 230 || t == 240;
                        }
                    }).eachTick(sim::step).run();
            String screens = result.telemetry().transmissions().toString();
            assertTrue(screens.contains("Saved 4 pollen"), screens);
            assertTrue(screens.contains("Saved 4 pollen. Motors stopped. Put in pollen to make 1"), screens);
            assertFalse(screens.contains("All 0..4 recorded"), screens);
        } finally { OpMode.blackboard.clear(); Logger.reset(); }
    }

    @Test void recordsAllConfirmedLoadsDiscardsCancellationAndStops() throws Exception {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        Files.createDirectories(Paths.get("build", "sim"));   // a fresh checkout has no build/sim yet
        Path dir = Files.createTempDirectory(Paths.get("build", "sim"), "pollen-").toAbsolutePath();
        Path log = dir.resolve("tuner.rlog");
        OpMode.blackboard.put("pollen.testDir", dir.toString());
        try {
            // No trigger is ever held: A starts a capture, the tuner stops the motors itself.
            // First attempt cancelled by B at tick 80; five complete windows start at 110,310,...
            double[] intakeAt = new double[2];
            org.horizon36596.simloop.opmode.OpModeRunResult result = OpModeRunner
                    .forTeamClass("org.firstinspires.ftc.teamcode.sim.ConfiguredPollenLoadTuner", sim.hardwareMap)
                    .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                    .initLoopTicks(5).activeTicks(1150).keepBlackboard(true)
                    .gamepads((phase,t,g1,g2) -> {
                        if (phase == OpModePhase.ACTIVE) {
                            g1.b = t == 80;
                            if (t == 200) intakeAt[0] = sim.intake.getPower();   // mid-capture
                            if (t == 300) intakeAt[1] = sim.intake.getPower();   // capture over, before next A
                            g1.a = t == 10 || (t >= 110 && t <= 910 && (t-110)%200 == 0);
                            // No dpad: the load must move 0 -> 4 by itself after each save.
                        }
                    }).eachTick(dt -> {
                        sim.step(dt);
                        Logger.recordOutput("Tuner/intake", sim.intake.getPower());
                        Logger.recordOutput("Tuner/transfer", sim.transfer.getPower());
                        Logger.recordOutput("Tuner/shooter", sim.shooter.getPower());
                        Logger.recordOutput("Tuner/gate", sim.gate.getPosition());
                    }).runLogged(BioHorsSim.ROBOT_CONFIG, log);
            String screens = result.telemetry().transmissions().toString();
            for (int i=0; i<=4; i++) assertTrue(screens.contains("Saved " + i + " pollen"), screens);
            assertTrue(screens.contains("Capture cancelled"), screens);
            assertTrue(screens.contains("All 0..4 recorded"), screens);
            assertTrue(intakeAt[0] > 0.5, "A alone runs the intake during a capture: " + intakeAt[0]);
            assertEquals(0, intakeAt[1], 1e-9, "the intake stops by itself when the capture ends");
            Path csv;
            try (java.util.stream.Stream<Path> files = Files.list(dir)) {
                csv = files.filter(p -> p.toString().endsWith(".csv")).findFirst().get();
            }
            List<String> lines = Files.readAllLines(csv);
            for (int load=0; load<=4; load++) {
                final int label=load;
                long count = lines.stream().skip(1).filter(row -> Integer.parseInt(row.split(",")[1]) == label).count();
                assertTrue(count >= 20 && count <= 31, "one valid window per label: " + load + " n=" + count);
            }
            assertFalse(lines.stream().skip(1).anyMatch(row -> row.startsWith("1,")), "cancelled capture excluded");
            RunResult r = RunResult.fromRlog("pollen tuner",log,1150);
            assertEquals(0, r.finalValue("RealOutputs/Tuner/intake"),1e-9);
            assertEquals(0, r.finalValue("RealOutputs/Tuner/transfer"),1e-9);
            assertEquals(0, r.finalValue("RealOutputs/Tuner/shooter"),1e-9);
            assertEquals(0.0, r.finalValue("RealOutputs/Tuner/gate"),1e-9);   // shut: SET BY HAND (the team, 2026-12-29)
            assertEquals(0,sim.intake.getPower(),1e-9,"STOP cleanup");
            assertEquals(0,sim.transfer.getPower(),1e-9,"STOP cleanup");
        } finally { OpMode.blackboard.clear(); Logger.reset(); }
    }
}
