package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.fakehardware.FakeServo;
import org.horizon36596.simloop.opmode.GamepadScript;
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

    /** Four stacked pollen pressing on the rollers, fraction of motor torque. PLACEHOLDER (as IntakeCurrentSensorTest). */
    static final double FULL_LOAD = 0.25;
    static final int INIT_LOOP_TICKS = 25;

    @AfterEach
    void clearBlackboard() {
        OpMode.blackboard.clear();
    }

    /** One loop's worth of what the devices were commanded. */
    static final class Sample {
        final double lightLeft, lightRight, gate, turretLeft, turretRight;
        final double lightLowUs, lightHighUs, turretLowUs, turretHighUs;
        double shooterRpm, transferPower;

        Sample(double lightLeft, double lightRight, double gate, double turretLeft, double turretRight,
               double lightLowUs, double lightHighUs, double turretLowUs, double turretHighUs) {
            this.lightLeft = lightLeft;
            this.lightRight = lightRight;
            this.gate = gate;
            this.turretLeft = turretLeft;
            this.turretRight = turretRight;
            this.lightLowUs = lightLowUs;
            this.lightHighUs = lightHighUs;
            this.turretLowUs = turretLowUs;
            this.turretHighUs = turretHighUs;
        }

        double lightLeft() { return lightLeft; }
        double lightRight() { return lightRight; }
        double gate() { return gate; }
        double turretLeft() { return turretLeft; }
        double lightLowUs() { return lightLowUs; }
        double lightHighUs() { return lightHighUs; }
        double turretLowUs() { return turretLowUs; }
        double turretHighUs() { return turretHighUs; }
        double shooterRpm() { return shooterRpm; }
        double transferPower() { return transferPower; }
    }

    @Test
    void bothLightsArePurpleThenGreenWithFourPollenThenPurpleAfterFiring() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        OpMode.blackboard.put(ConfiguredV2TeleOp.EMPTY_AMPS, BioHorsV2Sim.steadyIntakeAmps(0.0));
        OpMode.blackboard.put(ConfiguredV2TeleOp.FULL_AMPS, BioHorsV2Sim.steadyIntakeAmps(FULL_LOAD));

        // Intake the whole time. Ticks 90-179: four pollen stacked (the intake is loaded).
        // Tick 180: B opens the gate and fires them, so the load goes; tick 200: B closes it.
        List<Sample> s = run(sim, 250, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.right_trigger = 1f;
            g1.b = (tick >= 180 && tick < 183) || (tick >= 200 && tick < 203);
        }, tick -> sim.setIntakeLoad(tick >= 90 && tick < 180 ? FULL_LOAD : 0.0));

        assertBoth(s.get(0), PURPLE, "purple from the first loop");
        assertBoth(s.get(85), PURPLE, "intaking with fewer than four: purple");
        assertBoth(s.get(175), GREEN, "four aboard: green");
        assertBoth(s.get(240), PURPLE, "fired: back to purple");
        for (int i = 0; i < s.size(); i++) {
            assertEquals(s.get(i).lightLeft(), s.get(i).lightRight(), 1e-9, "both lights agree at tick " + i);
        }

        assertEquals(V2Constants.GATE_CLOSED, s.get(175).gate(), 1e-9, "gate closed while intaking");
        assertEquals(V2Constants.GATE_OPEN, s.get(190).gate(), 1e-9, "gate open while B has it firing");
        assertEquals(V2Constants.GATE_CLOSED, s.get(240).gate(), 1e-9, "gate closed again after");

        // The turret's servos get the wide 500-2500 us range; the lights must keep the SDK default
        // 600-2400 us, or every colour on goBILDA's chart shifts.
        Sample last = s.get(s.size() - 1);
        assertEquals(600.0, last.lightLowUs(), 1e-6, "light pulse range low");
        assertEquals(2400.0, last.lightHighUs(), 1e-6, "light pulse range high");
        assertEquals(V2Constants.SERVO_PWM_LOW_US, last.turretLowUs(), 1e-6, "turret pulse range low");
        assertEquals(V2Constants.SERVO_PWM_HIGH_US, last.turretHighUs(), 1e-6, "turret pulse range high");
    }

    @Test
    void holdingXBlinksBothLightsBlueThreeTimesWithTheTurretCentredThenPurple() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // Aim the whole time, so the turret is off centre unless the reset holds it. X held 0.8 s.
        List<Sample> s = run(sim, 250, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.left_trigger = 1f;
            g1.x = tick >= 50 && tick < 90;
        }, null);

        double centre = V2Constants.TURRET_CENTRE_POS;
        assertTrue(Math.abs(s.get(45).turretLeft() - centre) > 0.02,
                "aiming before the reset turns the turret off centre: " + s.get(45).turretLeft());
        assertBoth(s.get(45), PURPLE, "purple before the reset");

        int blueOnsets = 0;
        int firstBlink = -1, lastBlink = -1;
        boolean wasBlue = false;
        for (int i = 0; i < s.size(); i++) {
            Sample t = s.get(i);
            assertEquals(t.lightLeft(), t.lightRight(), 1e-9, "both lights blink together at tick " + i);
            boolean blue = t.lightLeft() == BLUE;
            boolean blinking = blue || t.lightLeft() == OFF;
            if (blue && !wasBlue) blueOnsets++;
            wasBlue = blue;
            if (blinking) {
                if (firstBlink < 0) firstBlink = i;
                lastBlink = i;
                assertEquals(centre, t.turretLeft(), 1e-9, "turret held centred while blinking, tick " + i);
            }
        }
        assertEquals(3, blueOnsets, "three separate blue blinks");
        // X went down at tick 50; RESET_HOLD_S (0.5 s) later the reset fires.
        assertTrue(firstBlink >= 74 && firstBlink <= 78, "the blink starts once X is held 0.5 s, at tick " + firstBlink);
        assertBoth(s.get(lastBlink + 5), PURPLE, "back to purple after the blinks");
        assertTrue(Math.abs(s.get(240).turretLeft() - centre) > 0.02, "and the turret aims again");
    }

    @Test
    void bTogglesTheGateOpenAndClosed() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // B tapped at tick 20 and again at tick 80, 0.06 s each.
        List<Sample> s = run(sim, 120, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.b = (tick >= 20 && tick < 23) || (tick >= 80 && tick < 83);
        }, null);
        assertEquals(V2Constants.GATE_CLOSED, s.get(10).gate(), 1e-9, "closed before B");
        assertEquals(V2Constants.GATE_OPEN, s.get(25).gate(), 1e-9, "B opens it");
        assertEquals(V2Constants.GATE_OPEN, s.get(70).gate(), 1e-9, "and it stays open with B let go");
        assertEquals(V2Constants.GATE_CLOSED, s.get(90).gate(), 1e-9, "B again closes it");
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
        // FIRE_WINDOW_S is 1.0 s = 50 loops at 0.02 s, written out here on purpose.
        int openLoops = lastOpen - firstOpen + 1;
        assertTrue(openLoops >= 49 && openLoops <= 51, "open for the 1 s window: " + openLoops + " loops");
        for (int i = firstOpen; i <= lastOpen; i++) {
            assertEquals(V2Constants.GATE_OPEN, s.get(i).gate(), 1e-9, "open through the window, tick " + i);
        }
        assertEquals(V2Constants.GATE_CLOSED, s.get(299).gate(), 1e-9, "closed after the window");
    }

    @Test
    void bumpersNudgeTheTurretAimOneDegreeAPress() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // The robot stands still, so the aim only moves for the nudge. RB tapped three times from
        // tick 30, then LB three times from tick 90.
        List<Sample> s = run(sim, 150, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.right_bumper = tick >= 30 && tick < 60 && (tick - 30) % 10 < 3;
            g1.left_bumper = tick >= 90 && tick < 120 && (tick - 90) % 10 < 3;
        }, null);
        double before = s.get(25).turretLeft();
        double afterRight = s.get(80).turretLeft();
        double afterLeft = s.get(140).turretLeft();
        // 1 deg of turret is 1/300 of servo travel at 1:1; RIGHT is clockwise, a lower position.
        assertEquals(before - 3.0 / 300.0, afterRight, 1e-6, "three RB presses: 3 deg right");
        assertEquals(before, afterLeft, 1e-6, "three LB presses back: no nudge left");
    }

    // Written out here on purpose, not read from the code: V1's idle (800 rpm) and the pollen
    // shooter's full target (3050 rpm). A pollen against the gate is modelled as half the
    // transfer's torque (a clear value: what a real one does is not measured).
    static final double IDLE_RPM = 800.0;
    static final double FULL_RPM = 3050.0;
    static final double POLLEN_AGAINST_GATE = 0.5;

    @Test
    void withNoPollenTheShooterIdlesAfterTheOneSecondCheck() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        List<Sample> s = run(sim, 300, (phase, tick, g1, g2) -> { }, null);
        // Sample 0 is one loop after PLAY: a flywheel already spinning through INIT would be near idle.
        assertTrue(s.get(0).shooterRpm() < IDLE_RPM / 2, "not spinning before PLAY: " + s.get(0).shooterRpm());
        assertTrue(s.get(10).transferPower() > 0.5, "the transfer runs to check for pollen at PLAY");
        assertEquals(0.0, s.get(70).transferPower(), 1e-9, "and stops after the 1 s check");
        for (int i = 200; i < 300; i++) {
            assertEquals(IDLE_RPM, s.get(i).shooterRpm(), 150.0, "idling with no pollen, tick " + i);
        }
    }

    @Test
    void aDriverTapDuringTheCheckEndsIt() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        // Outtake tapped at 0.2 s for 0.06 s, then let go: the check must not start again.
        List<Sample> s = run(sim, 80, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.left_trigger = tick >= 10 && tick < 13 ? 1f : 0f;
        }, null);
        assertTrue(s.get(5).transferPower() > 0.5, "checking before the tap");
        assertTrue(s.get(11).transferPower() < 0.0, "the tap runs the transfer out");
        for (int i = 14; i < 60; i++) {
            assertEquals(0.0, s.get(i).transferPower(), 1e-9, "the check stays over after the tap, tick " + i);
        }
    }

    @Test
    void withPollenAboardTheShooterSpinsAtFullSpeed() {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        startAt(sim, -40.0, -40.0, 0.0);
        sim.setTransferLoad(POLLEN_AGAINST_GATE);
        List<Sample> s = run(sim, 300, (phase, tick, g1, g2) -> { }, null);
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
        // from the idle 800 a volley that fired at once would have.
        assertTrue(s.get(firstOpen).shooterRpm() > 0.85 * FULL_RPM,
                "spun up before the gate opened (tick " + firstOpen + "): " + s.get(firstOpen).shooterRpm() + " rpm");
        for (int i = 550; i < 600; i++) {
            assertEquals(IDLE_RPM, s.get(i).shooterRpm(), 150.0, "back to idle after the volley, tick " + i);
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
            assertFalse(s.get(i).lightLeft() == BLUE || s.get(i).lightLeft() == OFF, "a tap must not blink, tick " + i);
        }
    }

    // ------------------------------------------------------------------ helpers

    private static void assertBoth(Sample t, double position, String why) {
        assertEquals(position, t.lightLeft(), 1e-9, "left light: " + why);
        assertEquals(position, t.lightRight(), 1e-9, "right light: " + why);
    }

    private static void startAt(BioHorsV2Sim sim, double x, double y, double h) {
        sim.placeAt(x, y, h);
        OpMode.blackboard.put("biohors.alliance", "RED");
        OpMode.blackboard.put("biohors.pose", new double[] {x, y, h});
        OpMode.blackboard.put("biohors.poseTimer", new SimElapsedTime(new FakeTimer()));
    }

    /** Runs the teleop; returns one sample per ACTIVE loop. {@code beforeTick} sets the world. */
    private static List<Sample> run(BioHorsV2Sim sim, int activeTicks, GamepadScript gamepads, IntConsumer beforeTick) {
        List<Sample> samples = new ArrayList<>();
        final OpModePhase[] phase = {OpModePhase.INIT};
        final int[] tick = {0};
        OpModeRunResult result = OpModeRunner.forTeamClass(ConfiguredV2TeleOp.CLASS, sim.hardwareMap)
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

    private static Sample sample(BioHorsV2Sim sim) {
        FakeServo l = sim.lightLeft;
        FakeServo t = sim.turretLeft;
        Sample s = new Sample(sim.lightLeft.getPosition(), sim.lightRight.getPosition(), sim.gate.getPosition(),
                sim.turretLeft.getPosition(), sim.turretRight.getPosition(),
                l.getPwmRange().usPulseLower, l.getPwmRange().usPulseUpper,
                t.getPwmRange().usPulseLower, t.getPwmRange().usPulseUpper);
        s.shooterRpm = sim.shooterRpm();
        s.transferPower = sim.transfer.getPower();
        return s;
    }
}
