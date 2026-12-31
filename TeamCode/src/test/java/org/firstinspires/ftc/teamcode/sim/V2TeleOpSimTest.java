package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;
import org.firstinspires.ftc.teamcode.teleop.VolleySequence;
import org.horizon36596.simloop.fakehardware.FakeServo;
import org.horizon36596.simloop.opmode.GamepadScript;
import org.horizon36596.simloop.loop.RunResult;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.function.IntConsumer;

/**
 * The V2 teleop, run unchanged in SimLoop against fake V2 hardware with scripted gamepads: both
 * RGB lights, the gate and the turret, end to end through BioHorsV2Robot and the real hardware
 * names. IndicatorLightsTest checks the light logic alone; this checks that the teleop wires it up.
 *
 * Every assertion is on what the fake devices were last commanded (a light shows the pulse it is
 * sent), sampled after each loop.
 */
class V2TeleOpSimTest {

    // goBILDA's chart for 3118-0808-0002 (SPEC), repeated here on purpose so a wrong value in
    // V2Constants cannot also be in the expectation.
    static final double PURPLE = 0.722;
    static final double GREEN = 0.500;
    static final double BLUE = 0.611;
    static final double OFF = 0.0;
    static final double RED = 0.277;
    static final double WHITE = 1.0;

    /** Four stacked pollen pressing on the rollers, fraction of motor torque. PLACEHOLDER (as IntakeCurrentSensorTest). */
    static final double FULL_LOAD = 0.25;
    static final int INIT_LOOP_TICKS = 25;

    /** The INIT tuning writes V2Constants.FLOWER_BAR_STOWED and _DOWN: put them back after each test. */
    private static final double STOWED_AT_LOAD = V2Constants.FLOWER_BAR_STOWED;
    private static final double DOWN_AT_LOAD = V2Constants.FLOWER_BAR_DOWN;

    @AfterEach
    void clearBlackboard() {
        OpMode.blackboard.clear();
        V2Constants.FLOWER_BAR_STOWED = STOWED_AT_LOAD;
        V2Constants.FLOWER_BAR_DOWN = DOWN_AT_LOAD;
    }

    /** One loop's worth of what the devices were commanded. */
    static final class Sample {
        final double light, gate, turretServo;
        final double lightLowUs, lightHighUs, turretLowUs, turretHighUs;
        double shooterRpm, transferPower, intakePower, flowerLeft, drivePower;
        /** The drive plant's true pose: field inches and radians CCW. */
        double x, y, headingRad;

        Sample(double light, double gate, double turretServo,
               double lightLowUs, double lightHighUs, double turretLowUs, double turretHighUs) {
            this.light = light;
            this.gate = gate;
            this.turretServo = turretServo;
            this.lightLowUs = lightLowUs;
            this.lightHighUs = lightHighUs;
            this.turretLowUs = turretLowUs;
            this.turretHighUs = turretHighUs;
        }

        double light() { return light; }
        double gate() { return gate; }
        double turretServo() { return turretServo; }
        double lightLowUs() { return lightLowUs; }
        double lightHighUs() { return lightHighUs; }
        double turretLowUs() { return turretLowUs; }
        double turretHighUs() { return turretHighUs; }
        double shooterRpm() { return shooterRpm; }
        double transferPower() { return transferPower; }
        double intakePower() { return intakePower; }
        double flowerLeft() { return flowerLeft; }
        double drivePower() { return drivePower; }
    }

    @Test
    void aFlowerCommandExceptionStillStopsDriveAndFeedMotors() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40, -40, 0);
        org.junit.jupiter.api.Assertions.assertThrows(RuntimeException.class, () ->
                run(sim, 120, (phase, tick, g1, g2) -> {
                    if (phase == OpModePhase.ACTIVE) {
                        g1.left_stick_y=-0.5f; g1.right_trigger=1f; g1.a=tick>=50;
                    }
                }, tick -> { if(tick==50) sim.flowerLeft.failNextWrite=true; }));
        for (org.horizon36596.simloop.fakehardware.FakeMotor motor : sim.driveMotors)
            assertEquals(0, motor.getPower(), 1e-9, "drive is stopped after mechanism exception");
        assertEquals(0, sim.intake.getPower(), 1e-9, "intake is stopped");
        assertEquals(0, sim.transfer.getPower(), 1e-9, "transfer is stopped");
    }

    @Test
    void shooterAndTelemetryShareTheRateLimitedVoltageReading() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40, -40, 0);
        run(sim, 100, (phase, tick, g1, g2) -> { }, null);
        // At most one read per BATTERY_READ_PERIOD_S over the 2 s of PLAY, plus a few in INIT: far
        // fewer than the 100 loops (a read every loop would be over 100).
        double cap = 2.0 / org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot.BATTERY_READ_PERIOD_S + 6;
        assertTrue(sim.battery.reads <= cap, "voltage reads bounded across INIT and 2 s of PLAY: "
                + sim.battery.reads + " (cap " + cap + ")");
        assertTrue(sim.battery.reads >= 5, "voltage is refreshed, not frozen forever");
    }

    @Test
    void collectingHasOnlyOneLightWriterPerLoop() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40, -40, 0);
        List<Integer> writes = new ArrayList<>();
        run(sim, 120, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.right_trigger = 1f;
        }, tick -> {
            if (tick > 1) writes.add(sim.light.writes);
            sim.light.writes = 0;
        });
        assertTrue(writes.stream().allMatch(n -> n <= 1), "no hidden colour writes between sampled loop outputs: " + writes);
    }

    @Test
    void bothLightsAreBlueWhileCollectingThenGreenWithFourPollen() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        OpMode.blackboard.put(ConfiguredV2TeleOp.EMPTY_AMPS, BioHorsV2Sim.steadyIntakeAmps(0.0));
        OpMode.blackboard.put(ConfiguredV2TeleOp.FULL_AMPS, BioHorsV2Sim.steadyIntakeAmps(FULL_LOAD));
        OpMode.blackboard.put(ConfiguredV2TeleOp.GATE_ON_B, true);   // B's toggle (off on the robot) fires them

        // Intake the whole time. Ticks 90-179: four pollen stacked (the intake is loaded).
        // Tick 180: B opens the gate and the held intake fires them, so the load goes; tick 200: B closes it.
        List<Sample> s = run(sim, 250, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.right_trigger = 1f;
            g1.b = (tick >= 180 && tick < 183) || (tick >= 200 && tick < 203);
        }, tick -> sim.setIntakeLoad(tick >= 90 && tick < 180 ? FULL_LOAD : 0.0));

        assertLightChain(s.get(0), PURPLE, "empty / not ready");
        assertLightChain(s.get(85), PURPLE, "no collecting colour");
        assertLightChain(s.get(175), GREEN, "four aboard: green");
        assertLightChain(s.get(240), PURPLE, "empty again after firing");

        assertEquals(V2Constants.GATE_CLOSED, s.get(175).gate(), 1e-9, "gate closed while intaking");
        assertEquals(V2Constants.GATE_OPEN, s.get(199).gate(), 1e-9, "gate open while B has it open (the intake trigger feeds)");
        assertEquals(V2Constants.GATE_CLOSED, s.get(240).gate(), 1e-9, "gate closed again after");

        // The turret's Axon spins on and on at 2500 us, so it gets 600-2400 us; the lights must keep the
        // SDK default, 600-2400 us too, or every colour on goBILDA's chart shifts.
        Sample last = s.get(s.size() - 1);
        assertEquals(600.0, last.lightLowUs(), 1e-6, "light pulse range low");
        assertEquals(2400.0, last.lightHighUs(), 1e-6, "light pulse range high");
        assertEquals(600.0, last.turretLowUs(), 1e-6, "turret pulse range low");
        assertEquals(2400.0, last.turretHighUs(), 1e-6, "turret pulse range high");
    }

    @Test
    void holdingXShowsBlueForFiveSecondsWhileTheTurretCentresForItsOwnHold() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // Aim the whole time, so the turret is off centre unless the reset holds it. X held 0.8 s.
        List<Sample> s = run(sim, 450, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.left_trigger = 1f;
            g1.x = tick >= 50 && tick < 90;
        }, null);

        double centre = V2Constants.TURRET_CENTRE_POS;
        assertTrue(Math.abs(s.get(45).turretServo() - centre) > 0.02,
                "aiming before the reset turns the turret off centre: " + s.get(45).turretServo());
        assertLightChain(s.get(45), PURPLE, "purple before the reset");

        int blueOnsets = 0, firstBlue = -1, lastBlue = -1;
        boolean wasBlue = false;
        for (int i = 0; i < s.size(); i++) {
            boolean blue = s.get(i).light() == BLUE;
            if (blue && !wasBlue) blueOnsets++;
            wasBlue = blue;
            if (blue) {
                if (firstBlue < 0) firstBlue = i;
                lastBlue = i;
            }
        }
        assertEquals(1, blueOnsets, "one uninterrupted blue reset hold");
        assertTrue(s.stream().noneMatch(t -> t.light() == OFF), "no dark frames during reset");
        // X went down at tick 50; RESET_HOLD_S (0.5 s) later the reset fires.
        assertTrue(firstBlue >= 74 && firstBlue <= 78, "the blue starts once X is held 0.5 s, at tick " + firstBlue);
        // SET BY HAND (the team, 2026-12-12): blue for 5 s = 250 loops, written out so a change shows.
        assertTrue(lastBlue - firstBlue >= 245 && lastBlue - firstBlue <= 252,
                "blue for 5 s: " + (lastBlue - firstBlue + 1) + " loops");
        assertLightChain(s.get(lastBlue + 5), PURPLE, "back to purple after the blue");
        // The turret has its own 0.9 s hold (RESET_TURRET_HOLD_S, 45 loops), not the light's 5 s.
        // It gets there along its motion profile, so not at once: about 0.7 s from here.
        for (int i = firstBlue + 36; i < firstBlue + 43; i++) {
            assertEquals(centre, s.get(i).turretServo(), 1e-9, "turret held centred after the reset, tick " + i);
        }
        assertTrue(Math.abs(s.get(firstBlue + 100).turretServo() - centre) > 0.02,
                "the turret aims again while the light is still blue: " + s.get(firstBlue + 100).turretServo());
        assertLightChain(s.get(firstBlue + 100), BLUE, "still blue when the turret is aiming again");
    }

    @Test
    void holdingGamepad2sXResetsLikeGamepad1s() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // Gamepad2's X held 0.8 s from tick 50; gamepad1 does nothing.
        List<Sample> s = run(sim, 200, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g2.x = tick >= 50 && tick < 90;
        }, null);
        int firstBlue = -1;
        for (int i = 0; i < s.size() && firstBlue < 0; i++) if (s.get(i).light() == BLUE) firstBlue = i;
        assertTrue(firstBlue >= 74 && firstBlue <= 78, "gamepad2's held X resets after 0.5 s, at tick " + firstBlue);
        for (int i = firstBlue + 36; i < firstBlue + 43; i++) {   // after its motion profile
            assertEquals(V2Constants.TURRET_CENTRE_POS, s.get(i).turretServo(), 1e-9, "turret centred by the reset, tick " + i);
        }
    }

    /** Blue wins (the team, 2026-12-12): an X reset during a shooter fault shows blue for the hold, then red. */
    @Test
    void anXResetDuringAShooterFaultShowsBlueThenRedAgain() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        sim.shooter.setMeasuredShaftSpeedFraction(0.0);   // the encoder reads zero: a shooter fault
        List<Sample> s = run(sim, 500, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.x = tick >= 150 && tick < 190;
        }, null);
        assertLightChain(s.get(140), RED, "the shooter fault is red before the reset");
        int firstBlue = -1;
        for (int i = 0; i < s.size(); i++) if (firstBlue < 0 && s.get(i).light() == BLUE) firstBlue = i;
        assertTrue(firstBlue >= 174 && firstBlue <= 178, "the reset fires once X is held 0.5 s, at tick " + firstBlue);
        for (int i = firstBlue; i < firstBlue + 245; i++) {
            assertLightChain(s.get(i), BLUE, "blue over the fault, tick " + i);
        }
        assertLightChain(s.get(firstBlue + 260), RED, "red again after the 5 s hold");
    }

    @Test
    void dpadDownTurnsTheShooterOffAndBackOn() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Double> power = new ArrayList<>();
        // Dpad down at tick 100 (off) and 250 (on); gamepad2's at 300 (off); Y at 340 (on again).
        // Four pollen pressing on the intake from 150 to 240, while it is off.
        List<Sample> s = run(sim, 400, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            power.add(sim.shooter.getPower());
            g1.right_trigger = tick >= 150 && tick < 240 ? 1f : 0f;
            g1.dpad_down = (tick >= 100 && tick < 103) || (tick >= 250 && tick < 253);
            g2.dpad_down = tick >= 300 && tick < 303;
            g1.y = tick >= 340 && tick < 343;
        }, tick -> sim.setIntakeLoad(tick >= 150 && tick < 240 ? FULL_LOAD : 0.0));
        assertTrue(s.get(95).shooterRpm() > 0.75 * IDLE_RPM, "idling before dpad down: " + s.get(95).shooterRpm());
        for (int i = 110; i < 250; i++) {
            assertEquals(0.0, power.get(i), 1e-9, "dpad down: the shooter is off, even with pollen aboard, tick " + i);
        }
        assertTrue(s.get(245).shooterRpm() < 0.4 * IDLE_RPM, "and the flywheel spins down: " + s.get(245).shooterRpm());
        assertTrue(s.get(295).shooterRpm() > 0.75 * IDLE_RPM, "dpad down again: back on: " + s.get(295).shooterRpm());
        assertEquals(0.0, power.get(330), 1e-9, "gamepad2's dpad down turns it off too");
        assertTrue(Math.abs(power.get(360)) > 0.1, "Y turns it back on for the volley: power " + power.get(360));
        assertTrue(telemetrySaid("OFF (dpad down"), "the Shooter line says it is off");
    }

    @Test
    void dpadDownDuringAVolleyCancelsIt() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // Y at tick 120 (after PLAY's pollen check) starts a volley; dpad down at tick 130, during its
        // spin-up, turns the shooter off.
        List<Sample> s = run(sim, 300, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.y = tick >= 120 && tick < 123;
            g1.dpad_down = tick >= 130 && tick < 133;
        }, null);
        for (int i = 135; i < 300; i++) {
            assertEquals(V2Constants.GATE_CLOSED, s.get(i).gate(), 1e-9, "no volley gate into a stopped flywheel, tick " + i);
            assertEquals(0.0, s.get(i).transferPower(), 1e-9, "nothing fed, tick " + i);
        }
    }

    @Test
    void dpadDownInAVolleysFireWindowShutsTheGateAtOnce() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // Y at tick 120 starts a volley. The first loop its gate is open (the fire window), dpad
        // down is pressed for 3 loops: the volley is cancelled mid-window.
        final int[] openAt = {-1};
        List<Sample> s = run(sim, 400, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.y = tick >= 120 && tick < 123;
            if (openAt[0] < 0 && sim.gate.getPosition() > V2Constants.GATE_CLOSED) openAt[0] = tick;
            g1.dpad_down = openAt[0] >= 0 && tick >= openAt[0] && tick < openAt[0] + 3;
        }, null);
        assertTrue(openAt[0] > 120, "the volley opened its gate: tick " + openAt[0]);
        for (int i = openAt[0] + 2; i < 400; i++) {
            // Shut within 0.4 s (it moves along a motion profile), the feed off at once.
            if (i >= openAt[0] + 20) assertEquals(V2Constants.GATE_CLOSED, s.get(i).gate(), 1e-9, "the gate shuts, tick " + i);
            assertEquals(0.0, s.get(i).transferPower(), 1e-9, "and feeding stops, tick " + i);
        }
    }

    @Test
    void withTheHoodOffNothingMovesTheHoodServo() {
        // As if no hood servo were fitted: V2Constants.HOOD_ENABLED is off, and here the shot table too.
        OpMode.blackboard.put(ConfiguredV2TeleOp.SHOT_TABLE, false);
        assertFalse(V2Constants.HOOD_ENABLED, "the hood is off");
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        sim.hood.setPosition(0.5);   // somewhere neither the auto setting nor a step, so any command shows
        List<Double> hood = new ArrayList<>();
        run(sim, 80, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            hood.add(sim.hood.getPosition());
            g1.dpad_up = tick >= 20 && tick < 23;
            g1.x = tick >= 50 && tick < 53;
            g1.back = tick >= 5 && tick < 8;       // the details view, where the Hood line is
        }, null);
        for (int i = 0; i < hood.size(); i++) {
            assertEquals(0.5, hood.get(i), 1e-9, "the hood servo is never sent a position, tick " + i);
        }
        assertTrue(telemetrySaid("off (removed"), "the Hood line says the hood is off");
        OpMode.blackboard.remove(ConfiguredV2TeleOp.SHOT_TABLE);
    }

    /** As the robot runs since 2026-12-30: the hood stays at 0 from INIT on, at every distance. */
    @Test
    void theRobotsHoodStaysWhereTheTeamPutIt() {
        for (double[] at : new double[][] {{-62.5, -62.4}, {-20.0, -46.0}}) {
            BioHorsV2Sim sim = new BioHorsV2Sim();
            sim.hood.setPosition(0.4);   // somewhere else, so only the opmode can put it there
            startAt(sim, at[0], at[1], 0.0);
            List<Double> hood = new ArrayList<>();
            run(sim, 100, (phase, tick, g1, g2) -> {
                if (phase == OpModePhase.ACTIVE) hood.add(sim.hood.getPosition());
            }, null);
            for (double p : hood) assertEquals(0.0, p, 1e-9);
        }
    }

    /** The hood as designed: it sits at 0.5 from INIT, and the servo's number only drops closer in
     *  (on the robot a higher number pushed the hood down into its stop). */
    @Test
    void theHoodStartsAtItsLowestAndLiftsCloserIn() {
        double last = 0.5;
        for (double[] at : new double[][] {{-62.5, -62.4}, {-48.0, -56.0}, {-40.0, -50.0}, {-20.0, -46.0}}) {   // far to near
            BioHorsV2Sim sim = new BioHorsV2Sim();
            startAt(sim, at[0], at[1], 0.0);
            OpMode.blackboard.put(ConfiguredV2TeleOp.DESIGNED_HOOD, true);
            List<Double> init = new ArrayList<>(), hood = new ArrayList<>();
            run(sim, 100, (phase, tick, g1, g2) -> {
                if (phase == OpModePhase.INIT_LOOP) init.add(sim.hood.getPosition());
                if (phase == OpModePhase.ACTIVE) hood.add(sim.hood.getPosition());
            }, null);
            assertEquals(0.5, init.get(init.size() - 1), 1e-9, "0.5 in INIT");
            for (double p : hood) assertTrue(p <= 0.5 + 1e-9 && p >= 0.5 - 10.0 / 300.0 - 1e-9, "inside its travel: " + p);
            double now = hood.get(99);
            assertTrue(at[0] < -62 ? now > 0.497 : now < last - 0.002, "from " + at[0] + ", " + at[1] + ": " + now + " after " + last);
            last = now;
        }
    }

    @Test
    void dpadUpRaisesTheHoodAndXPutsItBackDown() {
        // The driver's own hood (V2Constants.HOOD_ENABLED, off), with the shot table that replaced it off.
        OpMode.blackboard.put(ConfiguredV2TeleOp.SHOT_TABLE, false);
        OpMode.blackboard.put(ConfiguredV2TeleOp.HOOD_ENABLED, true);
        try {
            hoodWithTheHoodOn();
        } finally {
            OpMode.blackboard.remove(ConfiguredV2TeleOp.HOOD_ENABLED);
            OpMode.blackboard.remove(ConfiguredV2TeleOp.SHOT_TABLE);
        }
    }

    private void hoodWithTheHoodOn() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Double> hood = new ArrayList<>();
        // Dpad up tapped at 20 and 40 (gamepad1) and 60 (gamepad2); X tapped at 100.
        run(sim, 180, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            hood.add(sim.hood.getPosition());
            g1.dpad_up = (tick >= 20 && tick < 23) || (tick >= 40 && tick < 43);
            g2.dpad_up = tick >= 60 && tick < 63;
            g1.x = tick >= 100 && tick < 103;
            g2.dpad_up = g2.dpad_up || (tick >= 125 && tick < 128);
            g2.x = tick >= 150 && tick < 153;
        }, null);
        // V2Constants.HOOD_TELEOP_STEP (SET BY HAND), written out here on purpose so a changed step shows.
        double step = 0.05;
        assertEquals(V2Constants.HOOD_AUTO_POS, hood.get(10), 1e-9, "the hood starts at the auto's setting");
        assertEquals(V2Constants.HOOD_AUTO_POS + step, hood.get(30), 1e-9, "one dpad up: one step higher");
        assertEquals(V2Constants.HOOD_AUTO_POS + 2 * step, hood.get(50), 1e-9, "held for 3 loops, it moves once");
        assertEquals(V2Constants.HOOD_AUTO_POS + 3 * step, hood.get(80), 1e-9, "gamepad2's dpad up too");
        assertEquals(V2Constants.HOOD_AUTO_POS, hood.get(120), 1e-9, "X puts it back down");
        assertEquals(V2Constants.HOOD_AUTO_POS + step, hood.get(140), 1e-9, "gamepad2 raises it again");
        assertEquals(V2Constants.HOOD_AUTO_POS, hood.get(170), 1e-9, "and gamepad2's X puts it back down");
        assertTrue(telemetrySaid("dpad up = higher"), "the Hood line shows the controls");
    }

    @Test
    void bDoesNothingToTheGateOnTheRobot() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // The built setting (V2Constants.GATE_TOGGLE_ON_B off, the team 2026-12-13): B on either gamepad.
        List<Sample> s = run(sim, 120, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.b = tick >= 20 && tick < 23;
            g2.b = tick >= 60 && tick < 63;
        }, null);
        for (int i = 0; i < 120; i++) {
            assertEquals(V2Constants.GATE_CLOSED, s.get(i).gate(), 1e-9, "B leaves the gate shut, tick " + i);
        }
    }

    @Test
    void bTogglesTheGateOpenAndClosed() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        OpMode.blackboard.put(ConfiguredV2TeleOp.GATE_ON_B, true);   // with the toggle switched back on
        // B tapped at tick 20 and again at tick 80, 0.06 s each.
        List<Sample> s = run(sim, 120, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.b = (tick >= 20 && tick < 23) || (tick >= 80 && tick < 83);
        }, null);
        // The servo positions written out (the team, 2026-12-29): closed 0.
        assertEquals(0.0, s.get(10).gate(), 1e-9, "closed (0) before B");
        assertEquals(V2Constants.GATE_OPEN, s.get(25).gate(), 1e-9, "B opens it to GATE_OPEN, at once");
        assertEquals(V2Constants.GATE_OPEN, s.get(70).gate(), 1e-9, "and it stays open with B let go");
        for (int i = 30; i < 80; i++) {
            assertEquals(0.0, s.get(i).transferPower(), 1e-9, "B moves the gate only: the transfer stays off, tick " + i);
        }
        assertEquals(V2Constants.GATE_CLOSED, s.get(90).gate(), 1e-9, "B again closes it, at once");
        assertEquals(V2Constants.GATE_CLOSED, s.get(119).gate(), 1e-9, "and it stays closed");
    }

    @Test
    void yVolleyOpensTheGateOnceAtSpeedForItsWindowThenCloses() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // The shooter starts off; Y tapped at tick 10.
        List<Sample> s = run(sim, 300, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.y = tick >= 10 && tick < 13;
        }, null);
        int firstOpen = -1, lastOpen = -1;
        for (int i = 0; i < s.size(); i++) {
            if (s.get(i).gate() == V2Constants.GATE_OPEN) {
                if (firstOpen < 0) firstOpen = i;
                lastOpen = i;
            }
        }
        assertTrue(firstOpen > 0, "the volley opened the gate");
        // The shooter must spin up first: not the loop after Y.
        assertTrue(firstOpen >= 10 + 5, "the gate waits for the shooter to spin up, opened at tick " + firstOpen);
        // FIRE_WINDOW_S is 2.6 s (time for the last of 4 pollen) = 130 loops at 0.02 s, written
        // out here on purpose.
        int openLoops = lastOpen - firstOpen + 1;
        assertTrue(openLoops >= 129 && openLoops <= 131, "open for the 2.6 s window: " + openLoops + " loops");
        for (int i = firstOpen; i <= lastOpen; i++) {
            assertEquals(V2Constants.GATE_OPEN, s.get(i).gate(), 1e-9, "open through the window, tick " + i);
            // The volley feeds the intake at 0.9 and the transfer at 0.8 (the team, 2026-12-31), then both
            // at full power from 1.1 s = 55 loops in, for the last pollen: written out here on purpose.
            if (Math.abs(i - firstOpen - 55) <= 1) continue;   // the switch, a loop either way
            boolean last = i - firstOpen > 55;
            assertEquals(last ? 1.0 : 0.9, Math.abs(s.get(i).intakePower), 1e-9, "intake in the volley, tick " + i);
            assertEquals(last ? 1.0 : 0.8, Math.abs(s.get(i).transferPower), 1e-9, "transfer in the volley, tick " + i);
        }
        assertEquals(V2Constants.GATE_CLOSED, s.get(299).gate(), 1e-9, "closed after the window");
    }

    /** A Panels edit of FLOWER_BAR_DOWN while the bar is down moves it within one loop, with no
     *  button press (before, it waited for the next A). The edit is made in the OpMode's own copy of
     *  V2Constants, as Panels does, through ConfiguredV2TeleOp.SET_BAR_DOWN. */
    @Test
    void aPanelsEditOfTheBarsDownPositionMovesItWithinALoop() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 90, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.a = tick >= 5 && tick < 7;    // bar down
        }, tick -> {
            if (tick == 50) ((java.util.function.DoubleConsumer) OpMode.blackboard.get(ConfiguredV2TeleOp.SET_BAR_DOWN)).accept(0.3);
        });
        assertEquals(V2Constants.FLOWER_BAR_DOWN, s.get(45).flowerLeft, 1e-9, "down at its built position first");
        assertTrue(s.get(51).flowerLeft > V2Constants.FLOWER_BAR_DOWN, "it sets off within a loop, no button pressed");
        assertEquals(0.3, s.get(75).flowerLeft, 1e-9, "to the edited position");
    }

    /** A volley that fires on the spin-up timeout because the shooter cannot reach its speed (dpad
     *  right trims the target to 4400 rpm, above the sim flywheel's top of about 4050) is not
     *  READY: never green in the window. */
    @Test
    void aVolleyFiredOnTheTimeoutFarBelowSpeedIsNotReady() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 450, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.dpad_right = tick < 50 && tick % 2 == 0;        // 25 trims of +50: 3080 -> 4330
            g1.y = tick >= 60 && tick < 63;
        }, null);
        int open = 0;
        for (int i = 0; i < s.size(); i++) {
            if (s.get(i).gate() != V2Constants.GATE_OPEN) continue;
            open++;
            assertTrue(s.get(i).light != V2Constants.LIGHT_GREEN, "not green below speed, tick " + i
                    + " (" + Math.round(s.get(i).shooterRpm) + " rpm)");
        }
        assertTrue(open > 0, "the volley fired on the timeout");
    }

    /** A volley that fires at speed blinks green twice, then goes purple for the rest of the fire
     *  window and after it (the team, 2026-12-14). Written out on purpose: the blink step 0.15 s
     *  (V2Constants.LIGHT_SHOT_BLINK_STEP_S) is 7.5 loops at 50 Hz, so green, purple, green, purple
     *  over the first 30 loops after the gate opens. */
    @Test
    void aVolleyAtSpeedBlinksGreenTwiceThenPurple() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 300, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.y = tick >= 10 && tick < 13;
        }, null);
        int firstOpen = -1, lastOpen = -1;
        for (int i = 0; i < s.size(); i++) {
            if (s.get(i).gate() == V2Constants.GATE_OPEN) {
                if (firstOpen < 0) firstOpen = i;
                lastOpen = i;
            }
        }
        assertTrue(firstOpen > 0, "the volley fired");
        int greenRuns = 0;
        boolean wasGreen = false;
        for (int i = firstOpen - 2; i < firstOpen + 40; i++) {
            boolean green = s.get(i).light == V2Constants.LIGHT_GREEN;
            if (green && !wasGreen) greenRuns++;
            wasGreen = green;
        }
        assertEquals(2, greenRuns, "two green blinks as the volley fires");
        assertLightChain(s.get(firstOpen + 2), GREEN, "first blink");
        assertLightChain(s.get(firstOpen + 10), PURPLE, "between the blinks");
        assertLightChain(s.get(firstOpen + 17), GREEN, "second blink");
        for (int i = firstOpen + 32; i < s.size(); i++) {
            assertLightChain(s.get(i), PURPLE, "purple after the blink, tick " + i);
        }
        assertTrue(lastOpen > firstOpen + 32, "the fire window outlasts the blink");
    }

    @Test
    void bumpersNudgeTheTurretAimTwoDegreesAPress() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // The robot stands still, so the aim only moves for the nudge. RB tapped three times from
        // tick 60 (it has turned to the cell by then), then LB three times from tick 120.
        List<Sample> s = run(sim, 190, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.right_bumper = tick >= 60 && tick < 90 && (tick - 60) % 10 < 3;
            g1.left_bumper = tick >= 120 && tick < 150 && (tick - 120) % 10 < 3;
        }, null);
        double before = s.get(55).turretServo();
        double afterRight = s.get(115).turretServo();
        double afterLeft = s.get(180).turretServo();
        // 2 deg a press, written out (the team asked for 2 deg, up to 20). 1 deg of turret is 1/315
        // of servo travel at 1:1; RIGHT is clockwise, a lower position.
        assertEquals(before - 3 * 2.0 / 315.0, afterRight, 1e-6, "three RB presses: 6 deg right");
        assertEquals(before, afterLeft, 1e-6, "three LB presses back: no nudge left");
    }

    @Test
    void gamepad2sBumpersNudgeTheTurretToo() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // As above, on gamepad2 alone: RB three times from tick 60, LB once at tick 120.
        List<Sample> s = run(sim, 190, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g2.right_bumper = tick >= 60 && tick < 90 && (tick - 60) % 10 < 3;
            g2.left_bumper = tick >= 120 && tick < 123;
        }, null);
        double before = s.get(55).turretServo();
        assertEquals(before - 3 * 2.0 / 315.0, s.get(115).turretServo(), 1e-6, "three gamepad2 RB presses: 6 deg right");
        assertEquals(before - 2 * 2.0 / 315.0, s.get(180).turretServo(), 1e-6, "one gamepad2 LB press: 2 deg back");
    }

    @Test
    void bumpersStillNudgeTheTurretWithTheTurretHeldOnABadPose() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // The Y pod drops out at tick 20, so the pose is bad and the turret holds its last aim; RB
        // is then tapped twice from tick 40.
        List<Sample> s = run(sim, 100, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.right_bumper = tick >= 40 && tick < 60 && (tick - 40) % 10 < 3;
        }, tick -> {
            if (tick == 20) sim.pinpoint.forceFault(com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED);
        });
        double held = s.get(30).turretServo();
        assertEquals(held - 2 * 2.0 / 315.0, s.get(90).turretServo(), 1e-6,
                "two RB presses on a bad pose: 4 deg right of the held aim");
    }

    @Test
    void theBumperNudgeStopsAtTwentyDegrees() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // RB tapped fifteen times (30 deg asked for); the nudge must stop at 20 deg.
        List<Sample> s = run(sim, 250, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.right_bumper = tick >= 60 && tick < 210 && (tick - 60) % 10 < 3;
        }, null);
        assertEquals(s.get(59).turretServo() - 20.0 / 315.0, s.get(240).turretServo(), 1e-6,
                "fifteen RB presses: capped at 20 deg right");
    }

    // Written out here on purpose, not read from the code: V2's idle (2000 rpm, SET BY HAND: the team, 2026-12-31) and the pollen
    // shooter's full target (the shot table's close row, 3180 rpm, times 0.968: SET BY HAND, the team, 2026-12-31). A pollen against the gate is modelled as half the
    // transfer's torque (a clear value: what a real one does is not measured).
    static final double IDLE_RPM = 2000.0;
    static final double FULL_RPM = 3080.0;
    static final double POLLEN_AGAINST_GATE = 0.5;

    @Test
    void fromPlayTheShooterHoldsFullSpeedAndDpadDownStillTurnsItOff() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        OpMode.blackboard.put(ConfiguredV2TeleOp.ALWAYS_FULL, true);   // the always-full mode (off on the robot)
        // SHOOTER_ALWAYS_FULL on: no pollen, no Y. Dpad down at tick 300.
        List<Sample> s = run(sim, 450, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.dpad_down = tick >= 300 && tick < 303;
        }, null);
        assertTrue(s.get(0).shooterRpm() < IDLE_RPM / 2, "not spinning in INIT: " + s.get(0).shooterRpm());
        for (int i = 200; i < 300; i++) {
            assertEquals(FULL_RPM, s.get(i).shooterRpm(), 150.0, "full speed with no pollen, tick " + i);
        }
        assertTrue(s.get(449).shooterRpm() < IDLE_RPM, "dpad down turns it off: " + s.get(449).shooterRpm());
        // At speed and aimed at the cell from a good pose: ready to shoot, so green (and not before PLAY).
        // At speed and aimed, but no pollen aboard: purple, as green needs four (the team, 2026-12-14).
        assertLightChain(s.get(290), PURPLE, "ready at full speed with no pollen: not green");
        assertFalse(telemetrySaid("idle (no pollen)"), "never says idle while it is not idling");
        assertTrue(telemetrySaid("shooter OFF (dpad down to turn it on)"), "says it is off");
        for (int i = 0; i < 300; i++) {
            assertEquals(0.0, s.get(i).intakePower(), 1e-9, "nothing feeds by itself, tick " + i);
        }
    }

    @Test
    void nothingRunsByItselfAtPlayAndTheShooterIdles() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 300, (phase, tick, g1, g2) -> { }, null);
        // Sample 0 is one loop after PLAY: a flywheel already spinning through INIT would be near idle.
        assertTrue(s.get(0).shooterRpm() < IDLE_RPM / 2, "not spinning before PLAY: " + s.get(0).shooterRpm());
        // The PLAY check is off (the team, 2026-12-08): no driver input, so nothing feeds.
        for (int i = 0; i < 100; i++) {
            assertEquals(0.0, s.get(i).transferPower(), 1e-9, "the transfer stays off at PLAY, tick " + i);
            assertEquals(0.0, s.get(i).intakePower(), 1e-9, "the intake stays off at PLAY, tick " + i);
        }
        for (int i = 200; i < 300; i++) {
            assertEquals(IDLE_RPM, s.get(i).shooterRpm(), 150.0, "idling with no pollen, tick " + i);
        }
    }

    @Test
    void withThePlayCheckOnADriverTapEndsIt() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        OpMode.blackboard.put(ConfiguredV2TeleOp.PROBE_AT_PLAY, true);   // off on the robot
        // The left trigger tapped at 0.2 s for 0.06 s, then let go: the tap ends the check (it is too
        // short to outtake, OUTTAKE_DELAY_S), and the check must not start again.
        List<Sample> s = run(sim, 80, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.left_trigger = tick >= 10 && tick < 13 ? 1f : 0f;
        }, null);
        OpMode.blackboard.remove(ConfiguredV2TeleOp.PROBE_AT_PLAY);
        assertTrue(s.get(5).transferPower() > 0.5, "checking before the tap");
        for (int i = 12; i < 60; i++) {
            assertEquals(0.0, s.get(i).transferPower(), 1e-9, "the check stays over after the tap, tick " + i);
        }
    }

    @Test
    void withPollenAboardTheShooterSpinsAtFullSpeed() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        sim.setTransferLoad(POLLEN_AGAINST_GATE);
        // With no PLAY check the pollen is found when the driver runs the intake: held for 1 s.
        List<Sample> s = run(sim, 300, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.right_trigger = tick < 50 ? 1f : 0f;
        }, null);
        for (int i = 250; i < 300; i++) {
            assertEquals(FULL_RPM, s.get(i).shooterRpm(), 150.0, "full speed with pollen aboard, tick " + i);
        }
    }

    @Test
    void yWithNoPollenSpinsUpToFullThenBackToIdle() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // Idle by tick 150; Y at tick 150.
        List<Sample> s = run(sim, 600, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.y = tick >= 150 && tick < 153;
        }, null);
        assertEquals(IDLE_RPM, s.get(149).shooterRpm(), 150.0, "idle before Y");
        double peak = 0.0;
        for (int i = 150; i < 350; i++) peak = Math.max(peak, s.get(i).shooterRpm());
        assertTrue(peak > FULL_RPM - 150.0, "Y spins it up to full speed: peak " + peak);
        int firstOpen = -1;
        for (int i = 150; i < s.size() && firstOpen < 0; i++) if (s.get(i).gate() == V2Constants.GATE_OPEN) firstOpen = i;
        assertTrue(firstOpen > 0, "the volley fired");
        // Spun up first: within 15 % of full when the gate opens (it overshoots and settles), far
        // from the idle a volley that fired at once would have.
        assertTrue(s.get(firstOpen).shooterRpm() > 0.85 * FULL_RPM,
                "spun up before the gate opened (tick " + firstOpen + "): " + s.get(firstOpen).shooterRpm() + " rpm");
        for (int i = 550; i < 600; i++) {
            assertEquals(IDLE_RPM, s.get(i).shooterRpm(), 150.0, "back to idle after the volley, tick " + i);
        }
    }

    @Test
    void aboveTargetTheShooterCoastsAndIsNeverDrivenBackwards() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Double> power = new ArrayList<>();
        // Y at tick 150 (no pollen): full speed, the volley, then back to the idle, well below.
        List<Sample> s = run(sim, 900, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            power.add(sim.shooter.getPower());
            g1.y = tick >= 150 && tick < 153;
        }, null);
        int lastFull = -1;
        for (int i = 150; i < s.size(); i++) if (s.get(i).shooterRpm() > FULL_RPM - 150.0) lastFull = i;
        assertTrue(lastFull > 150 && lastFull < 700, "it reached full speed and left it: tick " + lastFull);
        int atIdle = -1;
        for (int i = lastFull; i < s.size() && atIdle < 0; i++) if (s.get(i).shooterRpm() < IDLE_RPM + 75.0) atIdle = i;
        System.out.printf(java.util.Locale.ROOT, "V2 spin-down %.0f -> %.0f rpm (within 75 of the idle): %.2f s%n",
                s.get(lastFull).shooterRpm(), IDLE_RPM, atIdle < 0 ? Double.NaN : (atIdle - lastFull) * 0.02);
        double minPower = 0.0;
        for (double pw : power) minPower = Math.min(minPower, pw);
        // Never reverse power, anywhere in the run (plugging: heat, current).
        assertTrue(minPower >= 0.0, "the shooter is never driven backwards: min power " + minPower);
        // Coasting: on the way down it only slows (5 rpm for the measurement), never pulled up and down.
        for (int i = lastFull + 1; i < s.size() && s.get(i).shooterRpm() > IDLE_RPM + 150.0; i++) {
            assertTrue(s.get(i).shooterRpm() <= s.get(i - 1).shooterRpm() + 5.0,
                    "coasting down, tick " + i + ": " + s.get(i - 1).shooterRpm() + " -> " + s.get(i).shooterRpm());
        }
        assertTrue(atIdle > 0, "and it does come down to the idle");
        for (int i = 850; i < 900; i++) {
            assertEquals(IDLE_RPM, s.get(i).shooterRpm(), 150.0, "holding the idle, tick " + i);
        }
    }

    @Test
    void atTheIdleTheShooterHoldsStillWithTheHubsSteppedVelocity() {
        // The hub's velocity: whole counts over 50 ms, about 43 rpm steps (the robot's log).
        BioHorsV2Sim sim = new BioHorsV2Sim();
        sim.shooter.setVelocityWindowS(HubVelocityFakeMotor.HUB_VELOCITY_WINDOW_S);
        startAt(sim, -40.0, -40.0, 0.0);
        List<Double> power = new ArrayList<>();
        List<Sample> s = run(sim, 500, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) power.add(sim.shooter.getPower());
        }, null);
        // From 4 s in, settled at the idle: the power stays steady (no jumps of 0.1 or more, never
        // cut to 0) and the wheel holds the idle within 80 rpm (the robot held
        // 1930 to 2045 at 2000 in its logs, 2026-12-31).
        double lo = Double.MAX_VALUE, hi = 0.0, maxStep = 0.0;
        for (int i = 200; i < 500; i++) {
            maxStep = Math.max(maxStep, Math.abs(power.get(i) - power.get(i - 1)));
            lo = Math.min(lo, s.get(i).shooterRpm());
            hi = Math.max(hi, s.get(i).shooterRpm());
            assertTrue(power.get(i) > 0.0, "the idle's power is never cut to 0, tick " + i);
        }
        assertTrue(maxStep < 0.1, "the idle's power changes by less than 0.1 a loop: " + maxStep);
        assertTrue(lo > IDLE_RPM - 80.0 && hi < IDLE_RPM + 80.0, "the idle holds within 80 rpm: " + lo + ".." + hi);
    }

    // ---------------------------------------------------------------- V1's utilities on V2

    // V2's flower bar positions (V2Constants, SET BY HAND by the team, on the 500-2500 us range)
    // and drive cap (0.6), written out here on purpose.
    static final double BAR_STOWED = 1.0;
    static final double BAR_DOWN = 0.22;   // V2Constants.FLOWER_BAR_DOWN, SET BY HAND (the team, 2026-12-29), written out

    /** A higher number is a higher bar: DOWN is the lowest, SHOOTING lifts it a little, STOWED is all the way back. */
    @Test
    void theFlowerBarsPositionsAreInOrder() {
        assertTrue(V2Constants.FLOWER_BAR_DOWN < V2Constants.FLOWER_BAR_SHOOTING, "shooting lifts the bar off down");
        assertTrue(V2Constants.FLOWER_BAR_SHOOTING < V2Constants.FLOWER_BAR_STOWED, "and stays below stowed");
    }
    static final double BAR_DOWN_DRIVE_CAP = 0.6;

    @Test
    void aTogglesTheFlowerBarAndItsDownPositionCapsTheDrive() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // Full stick forward the whole time; A tapped at tick 30 and again at tick 90.
        List<Sample> s = run(sim, 120, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.left_stick_y = -1f;
            g1.a = (tick >= 30 && tick < 33) || (tick >= 90 && tick < 93);
        }, null);
        assertEquals(BAR_STOWED, s.get(20).flowerLeft(), 1e-9, "stowed before A");
        assertTrue(s.get(20).drivePower() > 0.9, "full drive with the bar up: " + s.get(20).drivePower());
        assertEquals(BAR_DOWN, s.get(60).flowerLeft(), 1e-9, "A puts the bar down");
        assertTrue(s.get(60).drivePower() <= BAR_DOWN_DRIVE_CAP + 1e-9, "the drive is capped with the bar down: " + s.get(60).drivePower());
        assertEquals(BAR_STOWED, s.get(119).flowerLeft(), 1e-9, "A again stows it");
        assertTrue(telemetrySaid("BAR DOWN: slow"), "the Shot line says the bar is down");
    }

    @Test
    void theBarStartsAtV2sStowedSpotInInit() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        sim.flowerLeft.setPosition(0.5);   // somewhere else, so only the opmode can put it back
        startAt(sim, -40.0, -40.0, 0.0);
        List<Double> initBar = new ArrayList<>();
        run(sim, 5, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.INIT_LOOP) initBar.add(sim.flowerLeft.getPosition());
        }, null);
        assertEquals(BAR_STOWED, initBar.get(0), 1e-9, "INIT puts the bar at V2's stowed spot, all the way back (2500 us)");
        assertEquals(BAR_STOWED, sim.flowerRight.getPosition(), 1e-9, "the right servo gets the same number");
        assertEquals(com.qualcomm.robotcore.hardware.Servo.Direction.REVERSE, sim.flowerRight.getDirection(),
                "and is REVERSE, so it turns the mirrored way");
        assertTrue(telemetrySaid("Flower bar stow"), "INIT prints the stow number");
        assertEquals(500.0, sim.flowerLeft.getPwmRange().usPulseLower, 1e-9, "the wide pulse range, so 0.0 reaches lower than V1's");
        assertEquals(2500.0, sim.flowerRight.getPwmRange().usPulseUpper, 1e-9, "on both servos");
    }

    @Test
    void gamepad2RunsTheMechanismsLikeV1() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        OpMode.blackboard.put(ConfiguredV2TeleOp.GATE_ON_B, true);   // B's toggle, off on the robot
        // Gamepad2 only: left trigger held 30-59 (bar down), A held 70-79 (does nothing since
        // 2026-12-20: gamepad2 has no outtake), B tapped at 100.
        List<Sample> s = run(sim, 140, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g2.left_trigger = tick >= 30 && tick < 60 ? 1f : 0f;
            g2.a = tick >= 70 && tick < 80;
            g2.b = tick >= 100 && tick < 103;
        }, null);
        assertEquals(BAR_DOWN, s.get(59).flowerLeft(), 1e-9, "gamepad2's left trigger holds the bar down");
        assertEquals(BAR_STOWED, s.get(94).flowerLeft(), 1e-9, "and it stows when let go");
        for (int i = 68; i < 85; i++) {
            assertTrue(s.get(i).intakePower() >= 0.0 && s.get(i).transferPower() >= 0.0,
                    "gamepad2's A does not outtake, tick " + i);
        }
        assertEquals(V2Constants.GATE_CLOSED, s.get(95).gate(), 1e-9, "gate closed before gamepad2's B");
        assertEquals(V2Constants.GATE_OPEN, s.get(120).gate(), 1e-9, "gamepad2's B opens it");
    }

    @Test
    void aPoseJumpHoldsTheTurretUntilAnXReset() {
        // The hold on a PoseSanity fault is the TURRET_AIM_THROUGH_POSE_FAULT-off behaviour (on on the robot).
        OpMode.blackboard.put(ConfiguredV2TeleOp.AIM_THROUGH_FAULT, false);
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // At tick 60, for one loop, the Pinpoint says the robot is 30 in away (a glitch: no robot
        // drives that far in a loop). X held 150-185 (the reset).
        List<Sample> s = run(sim, 240, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.x = tick >= 150 && tick < 185;
        }, tick -> {
            if (tick == 60) sim.pinpoint.moveChassisTo((-40.0 + 30.0) * 25.4, -40.0 * 25.4, 0.0);
        });
        double held = s.get(58).turretServo();
        for (int i = 62; i < 150; i++) {
            assertEquals(held, s.get(i).turretServo(), 1e-9, "the turret holds on a jumped pose, tick " + i);
        }
        assertTrue(telemetrySaid("POSE INVALID"), "the Shot line says the pose is invalid");
        assertTrue(Math.abs(s.get(239).turretServo() - held) > 0.02, "after the X reset it aims again");
    }

    @Test
    void aPinpointFaultHoldsTheTurretAndSaysWhichPod() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // The robot drives forward so the aim keeps changing; the Y pod drops out at tick 60.
        List<Sample> s = run(sim, 120, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.left_stick_y = -0.5f;
        }, tick -> {
            if (tick == 60) sim.pinpoint.forceFault(com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED);
        });
        assertTrue(Math.abs(s.get(55).turretServo() - s.get(30).turretServo()) > 1e-4, "aiming while driving before the fault");
        // It finishes the little it was trailing by, then holds.
        double held = s.get(119).turretServo();
        assertEquals(held, s.get(62).turretServo(), 2.0 / 315.0, "within 2 deg of its last aim at once");
        for (int i = 80; i < 120; i++) {
            assertEquals(held, s.get(i).turretServo(), 1e-9, "the turret holds with the Pinpoint faulted, tick " + i);
        }
        assertTrue(telemetrySaid("Y POD NOT DETECTED"), "the telemetry names the missing pod");
        assertLightChain(s.get(50), PURPLE, "purple before the fault");
        for (int i = 65; i < 120; i++) assertLightChain(s.get(i), RED, "steady red with the pose faulted, tick " + i);
    }

    @Test
    void aShooterEncoderFaultFeedsNothingButBStillTogglesTheGate() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        OpMode.blackboard.put(ConfiguredV2TeleOp.GATE_ON_B, true);   // B's toggle, off on the robot
        // The shooter's encoder reads zero however fast it turns (as unplugged); B tapped at tick 10
        // to open the gate, and again at tick 160 to shut it.
        sim.shooter.setMeasuredShaftSpeedFraction(0.0);
        List<Sample> s = run(sim, 200, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.b = (tick >= 10 && tick < 13) || (tick >= 160 && tick < 163);
        }, null);
        assertEquals(V2Constants.GATE_OPEN, s.get(30).gate(), 1e-9, "B opens the gate");
        for (int i = 100; i < 150; i++) {
            // TEMPORARY (V2Constants.GATE_TOGGLE_IGNORES_SHOOTER_FAULT, on): the gate stays as B left it.
            assertEquals(V2Constants.GATE_OPEN, s.get(i).gate(), 1e-9, "B's gate stays open with the fault, tick " + i);
            assertTrue(s.get(i).transferPower() <= 0.0, "nothing fed with the fault, tick " + i);
        }
        assertEquals(V2Constants.GATE_CLOSED, s.get(190).gate(), 1e-9, "B again shuts it");
        assertTrue(telemetrySaid("shooter fault ignored"), "the Gate line says the fault is being ignored");
        assertTrue(telemetrySaid("SHOOTER FAULT"), "the Shot line says SHOOTER FAULT");
        for (int i = 100; i < 200; i++) assertLightChain(s.get(i), RED, "steady red with the shooter faulted, tick " + i);
    }

    /** The driver's screen (the team, 2026-12-17: "very crowded"): short by default, and gamepad1's
     *  back shows the details and hides them again. Written out on purpose: at most 6 lines. */
    @Test
    void theDriverScreenIsShortAndBackShowsTheDetails() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        run(sim, 300, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.back = (tick >= 100 && tick < 103) || (tick >= 200 && tick < 203);
        }, null);
        List<List<String>> screens = lastRun.telemetry().transmissions();
        int play = firstTelemetryWith("Pollen");
        assertTrue(play >= 0, "teleop screens were sent");
        List<String> driver = screens.get(play + 5);
        assertTrue(driver.size() <= 6, "the driver's screen is short: " + driver);
        assertFalse(String.join("|", driver).contains("Intake amps"), "no calibration lines: " + driver);
        boolean details = false;
        for (int i = play + 22; i < play + 38; i++) details |= String.join("|", screens.get(i)).contains("Intake amps");
        assertTrue(details, "back shows the details");
        List<String> after = screens.get(screens.size() - 2);
        assertFalse(String.join("|", after).contains("Intake amps"), "back again hides them: " + after);
    }

    @Test
    void lowBatteryAndTheEndgameShowOnTheShotLine() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // 95 s of teleop; the battery sags to 11.0 V at 10 s (V1's LOW_V is 11.5 V).
        List<Sample> endgameSamples = run(sim, 4750, (phase, tick, g1, g2) -> { }, tick -> {
            if (tick == 500) sim.battery.setVoltage(11.0);
        });
        // The endgame's start only rumbles: no yellow before the park blink of the last 10 s.
        assertTrue(endgameSamples.subList(4400, 4750).stream().noneMatch(t -> t.light() == 0.388),
                "no yellow endgame light");
        // Counted in screens after PLAY: the first with a teleop-only line is screen 0. A screen is
        // built every 0.1 s (V2TeleOp.TELEMETRY_PERIOD_S, written out here), so 10 a second.
        int play = firstTelemetryWith("Pollen");
        int low = firstTelemetryWith("LOW BATTERY") - play;
        int endgame = firstTelemetryWith("ENDGAME") - play;
        assertTrue(low > 100, "LOW BATTERY once it sagged (10 s), at screen " + low);
        assertTrue(low < 120, "within about a second of the sag, at screen " + low);
        // The endgame is the last 30 s of a 120 s teleop: from 90 s = 900 screens after PLAY.
        assertTrue(endgame >= 898 && endgame <= 902, "ENDGAME from 90 s, at screen " + endgame);
    }

    /** The park cue (the team, 2026-12-13): the last 10 s of the 120 s teleop blink purple 1 s, yellow
     *  1 s, and so on, purple first, and nothing else shows; here with the shooter at speed and an X
     *  reset's blue held into it, which both give way. */
    @Test
    void theLastTenSecondsBlinkPurpleAndYellowOnly() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 6000, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.y = tick >= 5300 && tick < 5303;          // a volley: green would show when ready
            g1.x = tick >= 5400 && tick < 5460;          // an X reset at 108 s: blue held 5 s, past 110 s
        }, null);
        // Written out on purpose: goBILDA purple 0.722, yellow 0.388 (SPEC); 110 s = loop 5500.
        for (int i = 5505; i < 5995; i++) {
            int second = (i - 5500) / 50;
            if ((i - 5500) % 50 < 3 || (i - 5500) % 50 > 47) continue;   // a loop either side of a change
            double want = second % 2 == 0 ? 0.722 : 0.388;
            assertEquals(want, s.get(i).light(), 1e-9, "the park blink at loop " + i + " (second " + second + ")");
        }
        assertTrue(s.subList(5300, 5490).stream().noneMatch(t -> t.light() == 0.388), "no yellow before the last 10 s");
    }

    /** The team's report (2026-12-14): one pollen aboard turned the light green. Green is for
     *  four aboard only, so one pollen against the gate, at speed and READY, stays purple. */
    @Test
    void onePollenAboardAndReadyStaysPurple() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        sim.setTransferLoad(POLLEN_AGAINST_GATE);
        List<Sample> s = run(sim, 500, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.right_trigger = tick < 50 ? 1f : 0f;
        }, null);
        assertTrue(telemetrySaid("READY"), "shot is ready");
        assertTrue(s.stream().noneMatch(t -> t.light() == WHITE), "no white");
        for (int i = 400; i < 500; i++) assertLightChain(s.get(i), PURPLE, "one pollen, ready: purple, tick " + i);
    }

    @Test
    void initShowsThePreMatchCheck() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        run(sim, 5, (phase, tick, g1, g2) -> { }, null);
        List<String> init = lastRun.telemetry().transmissions().get(0);
        String all = String.join("\n", init);
        assertTrue(all.contains("OK Pinpoint READY"), "the Pinpoint line: " + all);
        assertTrue(all.contains("battery 12.0 V"), "the battery line (the sim's 12.0 V): " + all);
        assertTrue(all.contains("OK shooter encoder at rest"), "the shooter encoder line: " + all);
        assertTrue(all.contains("OK flower bar servos"), "the flower bar line: " + all);
    }

    /** Green means only ready to shoot (the team, 2026-12-12): INIT is purple when the pre-match
     *  check passes and red when it fails, never green. */
    @Test
    void initIsPurpleWhenTheCheckPassesAndRedWhenItFails() {
        for (double volts : new double[] {13.0, 12.0}) {   // a charged battery passes; under 12.5 V fails
            BioHorsV2Sim sim = new BioHorsV2Sim();
            sim.battery.setVoltage(volts);
            startAt(sim, -40.0, -40.0, 0.0);
            int[] writesAtPlay = {-1};
            run(sim, 5, (phase, tick, g1, g2) -> {
                if (phase == OpModePhase.ACTIVE && writesAtPlay[0] < 0) writesAtPlay[0] = sim.light.written.size();
            }, null);
            String all = String.join("\n", lastRun.telemetry().transmissions().get(0));
            boolean ok = volts > 12.5;
            assertEquals(ok, all.contains("ALL OK"), volts + " V: the check " + (ok ? "passes" : "fails") + ": " + all);
            // The last colour INIT wrote before PLAY, and no green anywhere in INIT.
            List<Double> init = sim.light.written.subList(0, writesAtPlay[0]);
            assertTrue(!init.isEmpty(), "INIT wrote the light");
            assertLightChainIs(init.get(init.size() - 1), ok ? PURPLE : RED,
                    "INIT at " + volts + " V, the check " + (ok ? "passing" : "failing"));
            assertFalse(init.contains(GREEN), "green in INIT at " + volts + " V: " + init);
        }
    }

    @Test
    void tappingXDoesNotBlink() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 120, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.x = tick >= 20 && tick < 30;   // 0.2 s
        }, null);
        for (int i = 0; i < s.size(); i++) {
            assertFalse(s.get(i).light() == BLUE || s.get(i).light() == OFF, "a tap must not blink, tick " + i);
        }
    }

    /** A ball ground speed for the moving-shot test only, in/s. Not a measurement: picked so the
     *  lead at this strafe is a few degrees, under AimController.MAX_LEAD_RAD's 10 deg cap. */
    static final double TEST_BALL_SPEED = 300.0;

    @Test
    void aStrafingRobotsTurretLeadsAgainstItsMotion() {
        double[][] still = strafeAndRecordTurret(null);
        double[][] lead = strafeAndRecordTurret(TEST_BALL_SPEED);
        int k = 50;   // 1 s of strafing: at a steady speed, well short of anything
        assertEquals(still[k][0], lead[k][0], 1e-6, "the same path in both runs (x)");
        assertEquals(still[k][1], lead[k][1], 1e-6, "the same path in both runs (y)");
        double vx = (lead[k + 1][0] - lead[k - 1][0]) / 0.04, vy = (lead[k + 1][1] - lead[k - 1][1]) / 0.04;
        assertTrue(Math.hypot(vx, vy) > 20.0, "the robot is really strafing: " + Math.hypot(vx, vy) + " in/s");
        // The line of sight is where the turret points with no lead. The ball keeps the robot's
        // velocity, so the turret must turn against the velocity's sideways part by about
        // atan(sideways speed / ball speed), written out here rather than read from AimController.
        double los = lead[k][2] + Math.toRadians(still[k][3]);
        double sideways = -vx * Math.sin(los) + vy * Math.cos(los);   // CCW of the line of sight
        double expectedDeg = -Math.toDegrees(Math.atan(sideways / TEST_BALL_SPEED));
        double leadDeg = lead[k][3] - still[k][3];
        assertTrue(Math.abs(expectedDeg) > 3.0, "a lead worth testing: " + expectedDeg + " deg");
        assertEquals(expectedDeg, leadDeg, 0.25 * Math.abs(expectedDeg),
                "the turret leads against the strafe: " + leadDeg + " deg, expected about " + expectedDeg);
    }

    /** Strafes left for 2 s from the RED start; per active tick: x, y, heading, turret deg. */
    private static double[][] strafeAndRecordTurret(Double ballSpeed) {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        if (ballSpeed != null) OpMode.blackboard.put(ConfiguredV2TeleOp.BALL_SPEED, ballSpeed);
        double[][] out = new double[100][];
        run(sim, 100, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.left_stick_x = -0.6f;   // left: toward mid-field, away from the wall
        }, t -> out[t] = new double[] {sim.drivePlant.getX(), sim.drivePlant.getY(),
                sim.drivePlant.getHeading(), sim.turretDeg()});
        OpMode.blackboard.clear();
        return out;
    }

    @Test
    void theMatchLogRecordsTheShooterTurretAndPose() throws Exception {
        java.nio.file.Path dir = java.nio.file.Paths.get("build", "sim", "robot-log").toAbsolutePath();
        java.nio.file.Files.createDirectories(dir);
        java.nio.file.Path file = dir.resolve("v2-teleop-robot.rlog");
        java.nio.file.Files.deleteIfExists(file);
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        OpMode.blackboard.put(ConfiguredV2TeleOp.LOG_DIR, dir.toString());
        OpMode.blackboard.put(ConfiguredV2TeleOp.LOG_FILE, file.getFileName().toString());
        sim.setTransferLoad(POLLEN_AGAINST_GATE);   // pollen aboard: the shooter goes to full speed
        final double TABLE_RPM = 3080.0;   // 3183 x 0.968 = 3081.1, to the nearest 10: ShotTable's speed for this spot's 41.2 in, written out
        int ticks = 300;
        List<Sample> s = run(sim, ticks, (phase, tick, g1, g2) -> {
            // No PLAY check: the driver's intake, held for 1 s, finds the pollen.
            if (phase == OpModePhase.ACTIVE) g1.right_trigger = tick < 50 ? 1f : 0f;
        }, null);
        // The turret the last loop commanded (STOP then centres it, so not sim.turretDeg() after the
        // run): forward is the servo's middle, 315 deg of servo per unit, 1:1 to the turret.
        double lastLoopTurretDeg = (s.get(ticks - 1).turretServo() - 0.5) * 315.0;

        RunResult log = RunResult.fromRlog("V2TeleOp", file, ticks);
        assertTrue(log.frameCount() >= ticks - 2, "about one frame per loop: " + log.frameCount());
        // What the robot logged matches what the hardware did (the sim's truth), written out here.
        for (String stage : new String[] {"logBeginMs", "localizationMs", "commandsMs", "mechanismsMs",
                "cuesMs", "telemetryMs", "previousLoggingMs"}) {
            assertTrue(log.hasKey("RealOutputs/Loop/" + stage), "stage timing: " + stage);
            assertTrue(log.minValue("RealOutputs/Loop/" + stage) >= 0, "nonnegative stage timing");
        }
        assertEquals(TABLE_RPM, log.finalValue("RealOutputs/Shooter/targetRpm"), 1e-6, "target: full speed");
        // The flywheel speed, frame by frame through the spin-up to full speed (where it is far from
        // its target), matches the real one. The code reads the encoder BEFORE the world moves in its
        // loop and the sample is taken after, so loop i's log is the sim's speed at loop i - 1.
        List<Double> measured = log.metric("RealOutputs/Shooter/measuredRpm");
        List<Double> target = log.metric("RealOutputs/Shooter/targetRpm");
        int full = 0;
        while (full < target.size() && target.get(full) < TABLE_RPM - 1.0) full++;
        assertTrue(full < ticks - 30, "the shooter went to full speed: from loop " + full);
        int checked = 0;
        for (int i = full + 2; s.get(i - 1).shooterRpm() < 0.9 * TABLE_RPM; i++) {
            assertEquals(s.get(i - 1).shooterRpm(), measured.get(i), 200.0,
                    "the logged flywheel speed is the real one, loop " + i);
            checked++;
        }
        assertTrue(checked >= 2, "checked during the spin-up: " + checked + " loops");
        assertTrue(log.maxValue("RealOutputs/Shooter/power") > 0.3, "the flywheel was driven");
        assertEquals(lastLoopTurretDeg, log.finalValue("RealOutputs/Turret/commandDeg"), 0.1, "the logged turret angle is the one sent to the servos");
        assertEquals(-40.0, log.finalValue("RealOutputs/Drive/xIn"), 0.5, "the logged pose (x)");
        assertEquals(-40.0, log.finalValue("RealOutputs/Drive/yIn"), 0.5, "the logged pose (y)");
        assertTrue(log.keys().stream().anyMatch(k -> k.contains("Field/Robot")), "the field pose for the 2D/3D views: " + log.keys());
        assertTrue(log.keys().stream().anyMatch(k -> k.contains("Field/RobotComponents")), "the model's moving parts");
    }

    @Test
    void theRobotsFieldFrameIsTheSims() {
        for (double[] p : new double[][] {{0, 0, 0}, {-40, -40, 0.3}, {60, -12, -2.0}}) {
            org.psilynx.psikit.core.wpi.math.Pose2d robot = org.firstinspires.ftc.teamcode.utilities.RlogTelemetry.fieldPose(p[0], p[1], p[2]);
            org.psilynx.psikit.core.wpi.math.Pose2d sim = AdvantageScopeFrame.pose2d(p[0], p[1], p[2]);
            assertEquals(sim.getX(), robot.getX(), 1e-12);
            assertEquals(sim.getY(), robot.getY(), 1e-12);
            assertEquals(sim.getRotation().getRadians(), robot.getRotation().getRadians(), 1e-12);
        }
    }

    @Test
    void aFailedLogStartLeavesNothingRunning() throws Exception {
        java.nio.file.Path dir = java.nio.file.Paths.get("build", "sim", "robot-log").toAbsolutePath();
        java.nio.file.Files.createDirectories(dir);
        String savedDir = RlogTelemetry.DIR, savedFile = RlogTelemetry.FILE_NAME;
        boolean savedLive = RlogTelemetry.LIVE_SERVER;
        try {
            RlogTelemetry.DIR = dir.toString();
            RlogTelemetry.FILE_NAME = "failed-start.rlog";
            RlogTelemetry.LIVE_SERVER = false;
            // PsiKit's Logger.start() marks itself running, then reads the clock: a clock that throws
            // fails the start part way through.
            boolean started = RlogTelemetry.start("FailedStart", () -> {
                throw new IllegalStateException("no clock");
            });
            RlogTelemetry.stop(); // bounded wait for asynchronous failed-start cleanup
            assertTrue(!started && !RlogTelemetry.isRunning(), "the start failed");
            assertTrue(String.valueOf(RlogTelemetry.lastError()).contains("no clock"), "the reason is kept: " + RlogTelemetry.lastError());
            java.lang.reflect.Field running = org.psilynx.psikit.core.Logger.class.getDeclaredField("running");
            running.setAccessible(true);
            assertTrue(!running.getBoolean(null), "PsiKit's Logger was shut down, not left half started");
        } finally {
            RlogTelemetry.DIR = savedDir;
            RlogTelemetry.FILE_NAME = savedFile;
            RlogTelemetry.LIVE_SERVER = savedLive;
            org.psilynx.psikit.core.Logger.reset();
        }
    }

    // ------------------------------------------------------------------ helpers

    private static void assertLightChain(Sample t, double position, String why) {
        assertLightChainIs(t.light(), position, why);
    }

    private static void assertLightChainIs(double shown, double position, String why) {
        assertEquals(position, shown, 1e-9, "light chain: " + why);
    }

    static void startAt(BioHorsV2Sim sim, double x, double y, double h) {
        sim.placeAt(x, y, h);
        OpMode.blackboard.put("biohors.alliance", "RED");
        OpMode.blackboard.put("biohors.pose", new double[] {x, y, h});
        OpMode.blackboard.put("biohors.poseTimer", new SimElapsedTime(new FakeTimer()));
    }

    /** Runs the teleop; returns one sample per ACTIVE loop. {@code beforeTick} sets the world. */
    static List<Sample> run(BioHorsV2Sim sim, int activeTicks, GamepadScript gamepads, IntConsumer beforeTick) {
        List<Sample> samples = new ArrayList<>();
        final OpModePhase[] phase = {OpModePhase.INIT};
        final int[] tick = {0};
        lastRun = OpModeRunner.forTeamClass(ConfiguredV2TeleOp.CLASS, sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .keepBlackboard(true)
                .initLoopTicks(INIT_LOOP_TICKS)
                .activeTicks(activeTicks)
                .gamepads((p, t, g1, g2) -> {
                    phase[0] = p;
                    tick[0] = t;
                    if (p == OpModePhase.ACTIVE && beforeTick != null) beforeTick.accept(t);
                    gamepads.apply(p, t, g1, g2);
                })
                .eachTick(dt -> {
                    sim.step(dt);
                    if (phase[0] == OpModePhase.ACTIVE) samples.add(sample(sim));
                })
                .run();
        assertEquals(activeTicks, samples.size(), "one sample per active loop");
        return samples;
    }

    /** The last run's result, for its telemetry. */
    static OpModeRunResult lastRun;

    /** True if any telemetry transmission of the last run has a line containing {@code text}. */
    static boolean telemetrySaid(String text) {
        for (List<String> t : lastRun.telemetry().transmissions()) for (String line : t) if (line.contains(text)) return true;
        return false;
    }

    /** The first transmission index (counting INIT ones) with a line containing {@code text}, or -1. */
    private static int firstTelemetryWith(String text) {
        List<List<String>> all = lastRun.telemetry().transmissions();
        for (int i = 0; i < all.size(); i++) for (String line : all.get(i)) if (line.contains(text)) return i;
        return -1;
    }

    private static Sample sample(BioHorsV2Sim sim) {
        FakeServo l = sim.light;
        FakeServo t = sim.turretServo;
        Sample s = new Sample(sim.light.getPosition(), sim.gate.getPosition(),
                sim.turretServo.getPosition(),
                l.getPwmRange().usPulseLower, l.getPwmRange().usPulseUpper,
                t.getPwmRange().usPulseLower, t.getPwmRange().usPulseUpper);
        s.shooterRpm = sim.shooterRpm();
        s.transferPower = sim.transfer.getPower();
        s.intakePower = sim.intake.getPower();
        s.flowerLeft = sim.flowerLeft.getPosition();
        double drive = 0.0;
        for (org.horizon36596.simloop.fakehardware.FakeMotor m : sim.driveMotors) drive = Math.max(drive, Math.abs(m.getPower()));
        s.drivePower = drive;
        s.x = sim.drivePlant.getX();
        s.y = sim.drivePlant.getY();
        s.headingRad = sim.drivePlant.getHeading();
        return s;
    }

    // ------------------------------------------------------------------ MANUAL mode (double-tap X)

    /** Two X taps 0.2 s apart (inside V2TeleOp.DOUBLE_TAP_S), starting at {@code tick}. */
    static boolean doubleTap(int tick, int at) {
        return (tick >= at && tick < at + 3) || (tick >= at + 10 && tick < at + 13);
    }

    /** How far the robot's heading is from RED's south cell's shot aim point (where -40, -40 aims), degrees. */
    private static double cellErrorDeg(Sample t) {
        double[] c = {-12.75, -15.264};   // SPEC: the cell's middle, -9.264; SET FROM SIM: 6 in toward its opening
        return Math.toDegrees(Math.IEEEremainder(Math.atan2(c[1] - t.y, c[0] - t.x) - t.headingRad, 2 * Math.PI));
    }

    @Test
    void aDoubleTapOfXEntersManualAndTheTurretStaysForwardWhileTheRobotTurns() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 200, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.x = doubleTap(tick, 20);
            g1.right_stick_x = tick >= 60 ? 0.5f : 0f;   // the driver turns the robot by hand
        }, null);
        assertTrue(telemetrySaid("MANUAL (turret locked forward)"), "the telemetry says MANUAL");
        assertTrue(Math.abs(s.get(199).headingRad - s.get(60).headingRad) > Math.toRadians(30),
                "the robot turned by hand");
        for (int i = 80; i < 200; i++) {
            assertEquals(V2Constants.TURRET_CENTRE_POS, s.get(i).turretServo(), 1e-9,
                    "the turret stays locked forward in MANUAL, tick " + i);
        }
        assertTrue(s.stream().noneMatch(t -> t.light() == BLUE), "a double tap is not a reset");
    }

    @Test
    void aDoubleTapOfGamepad2sXEntersManualToo() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 200, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g2.x = doubleTap(tick, 20);
            g1.right_stick_x = tick >= 60 ? 0.5f : 0f;
        }, null);
        assertTrue(telemetrySaid("MANUAL (turret locked forward)"), "gamepad2's double tap: MANUAL");
        for (int i = 80; i < 200; i++) {
            assertEquals(V2Constants.TURRET_CENTRE_POS, s.get(i).turretServo(), 1e-9, "turret locked, tick " + i);
        }
        assertTrue(s.stream().noneMatch(t -> t.light() == BLUE), "and not a reset");
    }

    @Test
    void theLeftTriggerOuttakesOnlyOnceHeldASecondAndAHalf() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // Held 1.2 s from tick 20 (too short), then held 3 s from tick 120.
        List<Sample> s = run(sim, 300, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.left_trigger = (tick >= 20 && tick < 80) || (tick >= 120 && tick < 270) ? 1f : 0f;
        }, null);
        // OUTTAKE_DELAY_S, SET BY HAND (the team, 2026-12-31): 1.5 s = 75 loops, written out.
        for (int i = 0; i < 193; i++) {
            assertTrue(s.get(i).intakePower() >= 0.0, "no outtake before 1.5 s of holding, tick " + i);
        }
        for (int i = 197; i < 270; i++) {
            assertTrue(s.get(i).intakePower() < 0.0 && s.get(i).transferPower() < 0.0, "outtaking after 1.5 s, tick " + i);
        }
        for (int i = 273; i < 300; i++) {
            assertTrue(s.get(i).intakePower() >= 0.0, "it stops when let go, tick " + i);
        }
    }

    @Test
    void aSlowDoublePressDoesNotEnterManual() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // Two taps 0.6 s apart: over DOUBLE_TAP_S (0.4 s).
        List<Sample> s = run(sim, 150, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.x = (tick >= 20 && tick < 23) || (tick >= 50 && tick < 53);
        }, null);
        assertFalse(telemetrySaid("MANUAL (turret locked forward)"), "two slow presses are not a double tap");
        assertTrue(Math.abs(s.get(140).turretServo() - V2Constants.TURRET_CENTRE_POS) > 0.02,
                "the turret still tracks the cell: " + s.get(140).turretServo());
    }

    @Test
    void inManualTheLeftTriggerTurnsTheChassisToTheCellAndDoesNotOuttake() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 300, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.x = doubleTap(tick, 20);
            g1.left_trigger = tick >= 60 ? 1f : 0f;
        }, null);
        double before = Math.abs(cellErrorDeg(s.get(59)));
        double after = Math.abs(cellErrorDeg(s.get(299)));
        assertTrue(before > 30.0, "the robot starts well off the cell: " + before + " deg");
        assertTrue(after < 5.0, "the left trigger turned the chassis to face the cell: " + after + " deg");
        for (int i = 70; i < 300; i++) {
            assertTrue(s.get(i).intakePower() >= 0.0, "no outtake in MANUAL on the left trigger, tick " + i);
            assertEquals(V2Constants.TURRET_CENTRE_POS, s.get(i).turretServo(), 1e-9, "turret locked, tick " + i);
        }
        assertTrue(telemetrySaid("auto-aim: turning to the cell"), "the telemetry says it is aiming");
    }

    @Test
    void inManualWithABadPoseTheLeftTriggerDoesNothing() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 200, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.x = doubleTap(tick, 20);
            g1.left_trigger = tick >= 60 ? 1f : 0f;
        }, tick -> {
            if (tick == 50) sim.pinpoint.forceFault(com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED);
        });
        assertEquals(s.get(59).headingRad, s.get(199).headingRad, Math.toRadians(1.0),
                "with a bad pose the left trigger does not turn the robot");
        for (int i = 60; i < 200; i++) {
            assertTrue(s.get(i).intakePower() >= 0.0, "and does not outtake either, tick " + i);
        }
        assertTrue(telemetrySaid("auto-aim off: bad pose"), "the telemetry says why");
    }

    @Test
    void aSecondDoubleTapLeavesManual() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 450, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.x = doubleTap(tick, 20) || doubleTap(tick, 250);
            g1.left_trigger = (tick >= 60 && tick < 240) || tick >= 300 ? 1f : 0f;
            g1.right_stick_x = tick >= 265 && tick < 290 ? 0.5f : 0f;   // turned off the cell by hand
        }, null);
        // In MANUAL: the left trigger aims the chassis, the turret is locked.
        assertTrue(Math.abs(cellErrorDeg(s.get(239))) < 1.0, "MANUAL: the chassis faced the cell");
        assertEquals(V2Constants.TURRET_CENTRE_POS, s.get(239).turretServo(), 1e-9, "MANUAL: turret locked");
        // Back in turret mode: the left trigger outtakes, the chassis is not turned by it, the turret tracks.
        double heading = s.get(360).headingRad;   // after the hand turn's coast has died away
        // The trigger went down at 300; it outtakes once held OUTTAKE_DELAY_S (1.5 s = 75 loops).
        for (int i = 305; i < 371; i++) {
            assertTrue(s.get(i).intakePower() >= 0.0, "not yet: the outtake waits 1.5 s, tick " + i);
        }
        for (int i = 380; i < 450; i++) {
            assertTrue(s.get(i).intakePower() < 0.0, "out of MANUAL the left trigger outtakes again, tick " + i);
        }
        assertEquals(heading, s.get(449).headingRad, Math.toRadians(1.0), "no chassis aim out of MANUAL");
        // Turned off the cell by hand, the turret swings to track it again.
        assertTrue(Math.abs(s.get(449).turretServo() - V2Constants.TURRET_CENTRE_POS) > 0.02,
                "the turret tracks again: " + s.get(449).turretServo());
    }

    // ------------------------------------------------------------------ no still-robot hold

    /** The turret's commanded angle from its left servo, degrees (+ = left). */
    private static double turretDeg(Sample t) {
        return (t.turretServo() - V2Constants.TURRET_CENTRE_POS) * V2Constants.SERVO_RANGE_DEG
                * V2Constants.TURRET_DEG_PER_SERVO_DEG;
    }

    /** The pose estimate creeps: the robot's heading turns {@code totalDeg} evenly over ticks 100-300. */
    private static IntConsumer headingCreep(BioHorsV2Sim sim, double totalDeg) {
        return tick -> {
            if (tick >= 100 && tick < 300) {
                sim.drivePlant.setPose(sim.drivePlant.getX(), sim.drivePlant.getY(),
                        sim.drivePlant.getHeading() + Math.toRadians(totalDeg / 200.0));
            }
        };
    }

    /** The still-robot hold was removed (the team, 2026-12-20): with the robot still, the turret follows a
     *  slow heading change. Since 2026-12-30 it may sit up to 0.3 deg off, so noise does not work the servo. */
    @Test
    void withTheRobotStillTheTurretFollowsEvenASmallHeadingChange() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 350, (phase, tick, g1, g2) -> { }, headingCreep(sim, 1.0));   // over ticks 100-300
        double start = turretDeg(s.get(95));
        for (int i = 100; i < 350; i++) {
            double wanted = start - Math.min(1.0, (i - 100) / 200.0);
            assertEquals(wanted, turretDeg(s.get(i)), 0.35, "follows the heading, tick " + i);
        }
    }

    // ------------------------------------------------------------------ aiming through a pose fault

    /** The robot is put 8 in past the west wall at tick 50 (a latched OFF FIELD fault), then turned
     *  by hand from tick 80. Returns the samples; the flag is set through the blackboard. */
    private static List<Sample> offFieldThenTurn(BioHorsV2Sim sim, boolean aimThrough) {
        startAt(sim, -40.0, -40.0, 0.0);
        OpMode.blackboard.put(ConfiguredV2TeleOp.AIM_THROUGH_FAULT, aimThrough);
        OpMode.blackboard.put(ConfiguredV2TeleOp.CHECK_OFF_FIELD, true);   // the OFF FIELD fault (off on the robot)
        return run(sim, 200, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.right_stick_x = tick >= 80 && tick < 120 ? 0.4f : 0f;
        }, tick -> {
            if (tick == 50) sim.drivePlant.setPose(-78.0, -40.0, sim.drivePlant.getHeading());
        });
    }

    @Test
    void onALatchedOffFieldFaultTheTurretStillAimsAtTheGoal() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        List<Sample> s = offFieldThenTurn(sim, true);
        assertTrue(telemetrySaid("POSE SUSPECT: turret still aiming"), "the telemetry says it is still aiming");
        for (int i = 60; i < 200; i++) assertLightChain(s.get(i), RED, "the fault still shows red, tick " + i);
        // Turned by hand about 40 deg: the turret turns back the other way to keep facing the cell.
        double turned = Math.toDegrees(s.get(199).headingRad - s.get(70).headingRad);
        double turretMoved = turretDeg(s.get(199)) - turretDeg(s.get(70));
        assertTrue(Math.abs(turned) > 20.0, "the robot turned: " + turned + " deg");
        assertTrue(Math.abs(turretMoved + turned) < 5.0,
                "the turret keeps facing the cell: robot " + turned + " deg, turret " + turretMoved + " deg");
    }

    @Test
    void withTheFlagOffAnOffFieldFaultHoldsTheTurret() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        List<Sample> s = offFieldThenTurn(sim, false);
        assertTrue(telemetrySaid("POSE INVALID: turret holding"), "the telemetry says it holds");
        double held = s.get(60).turretServo();
        for (int i = 60; i < 200; i++) assertEquals(held, s.get(i).turretServo(), 1e-9, "the turret holds, tick " + i);
    }

    // ------------------------------------------------------------------ the off-field check (off in V2)

    /** The team's case: the robot is really on the field (x -64) but its pose estimate is offset
     *  16 in west (the teleop starts from a handed pose of x -80), 3.3 in past the off-field line
     *  (70.7 + 6). It sits still, so there is no jump. */
    private static List<Sample> poseOffTheField(BioHorsV2Sim sim, Boolean checkOffField) {
        startAt(sim, -64.0, -40.0, 0.0);
        OpMode.blackboard.put("biohors.pose", new double[] {-80.0, -40.0, 0.0});
        if (checkOffField != null) OpMode.blackboard.put(ConfiguredV2TeleOp.CHECK_OFF_FIELD, checkOffField);
        return run(sim, 300, (phase, tick, g1, g2) -> { }, null);
    }

    @Test
    void offTheFieldIsNoFaultInV2AndTheShotCanBeReady() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        OpMode.blackboard.put(ConfiguredV2TeleOp.ALWAYS_FULL, true);   // at speed with no pollen, so it can be ready
        List<Sample> s = poseOffTheField(sim, null);   // the robot's setting: off
        assertFalse(telemetrySaid("OFF FIELD"), "no OFF FIELD fault");
        for (int i = 100; i < 300; i++) assertTrue(s.get(i).light() != RED, "no red, tick " + i);
        assertTrue(telemetrySaid("READY"), "at speed and aimed off the field: ready to shoot");
        assertLightChain(s.get(299), PURPLE, "ready, but no pollen aboard: not green");
    }

    @Test
    void withTheOffFieldCheckOnItFaultsAsBefore() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        List<Sample> s = poseOffTheField(sim, true);
        assertTrue(telemetrySaid("OFF FIELD"), "the OFF FIELD fault");
        for (int i = 150; i < 300; i++) assertLightChain(s.get(i), RED, "red with the check on, tick " + i);
    }

    // ------------------------------------------------------------------ distance to the cell

    @Test
    void theDistanceToTheCellIsLoggedFromTheTurretPivot() throws java.io.IOException {
        java.nio.file.Path dir = java.nio.file.Paths.get("build", "sim", "robot-log").toAbsolutePath();
        java.nio.file.Files.createDirectories(dir);
        java.nio.file.Path file = dir.resolve("v2-teleop-distance.rlog");
        java.nio.file.Files.deleteIfExists(file);
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, Math.PI / 2);   // RED, facing north, on the south half
        OpMode.blackboard.put(ConfiguredV2TeleOp.LOG_DIR, dir.toString());
        OpMode.blackboard.put(ConfiguredV2TeleOp.LOG_FILE, file.getFileName().toString());
        int ticks = 50;
        run(sim, ticks, (phase, tick, g1, g2) -> { }, null);
        // By hand: facing north, the pivot is 0.21 in behind the drive centre, so at (-40, -40.21).
        double[] cell = org.firstinspires.ftc.teamcode.aim.FieldTargets.cellAimPoint(
                org.firstinspires.ftc.teamcode.aim.Alliance.RED, org.firstinspires.ftc.teamcode.aim.FieldTargets.Cell.SOUTH);
        double expected = Math.hypot(cell[0] - (-40.0), cell[1] - (-40.21));
        RunResult log = RunResult.fromRlog("V2TeleOp distance", file, ticks);
        assertEquals(expected, log.finalValue("RealOutputs/Shot/distanceIn"), 0.01, "logged distance from the turret pivot");
        assertTrue(telemetrySaid(String.format(java.util.Locale.ROOT, "%.1f in (RED SOUTH)", expected)),
                "the Driver Station line shows it to one decimal");
    }
}
