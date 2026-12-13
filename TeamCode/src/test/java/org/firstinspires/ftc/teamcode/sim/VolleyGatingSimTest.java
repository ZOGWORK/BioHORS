package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.teleop.GatedFeeder;
import org.horizon36596.simloop.opmode.GamepadScript;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.sim.FakeTimer;
import org.horizon36596.simloop.sim.SimElapsedTime;
import org.horizon36596.simloop.simclock.SimClockLoader;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * V2 TeleOp's Y volley with real pollen in the transfer (VolleyBalls: each one going into the wheel
 * slows the flywheel), on the hub's stepped velocity: speed-gated feeding (GatedFeeder) against the
 * old timed window.
 */
class VolleyGatingSimTest {

    static final double DT = 0.02;
    /** The shooter's velocity read exactly (0), as in the other V2 TeleOp tests. With the hub's
     *  50 ms steps (HubVelocityFakeMotor.HUB_VELOCITY_WINDOW_S) the V2 speed loop at kP 0.02 rings
     *  about +-170 rpm at 3150 in the sim with no pollen at all, and gating cannot remove ringing:
     *  there the old window spread the 4 by 564 rpm and gating by 212 (2026-12-13). */
    static final double HUB_WINDOW_S = 0.0;
    static final int INIT_LOOP_TICKS = 25;
    static final double TARGET = MechanismConstants.V2_SHOOTER.targetRpm;

    @AfterEach
    void clearBlackboard() {
        OpMode.blackboard.clear();
    }

    /** One run's record: per tick the gate, the transfer's power and the true rpm. */
    static final class Run {
        final VolleyBalls balls;
        final List<Boolean> gateOpen = new ArrayList<>();
        final List<Double> transfer = new ArrayList<>();
        final List<Double> rpm = new ArrayList<>();

        Run(VolleyBalls balls) {
            this.balls = balls;
        }

        int firstOpen() {
            return gateOpen.indexOf(true);
        }

        int lastOpen() {
            return gateOpen.lastIndexOf(true);
        }
    }

    static Run run(int pollen, boolean gated, int activeTicks, GamepadScript gamepads) {
        BioHorsV2Sim sim = new BioHorsV2Sim();
        sim.shooter.setVelocityWindowS(HUB_WINDOW_S);
        sim.placeAt(-40.0, -40.0, 0.0);
        OpMode.blackboard.put("biohors.alliance", "RED");
        OpMode.blackboard.put("biohors.pose", new double[] {-40.0, -40.0, 0.0});
        OpMode.blackboard.put("biohors.poseTimer", new SimElapsedTime(new FakeTimer()));
        OpMode.blackboard.put(ConfiguredV2TeleOp.GATED_FEED, gated);
        Run r = new Run(new VolleyBalls(sim, pollen));
        final OpModePhase[] phase = {OpModePhase.INIT};
        OpModeRunner.forTeamClass(ConfiguredV2TeleOp.CLASS, sim.hardwareMap)
                .teamPackages("org.firstinspires.ftc.teamcode.", SimClockLoader.PEDRO_PATHING)
                .keepBlackboard(true)
                .initLoopTicks(INIT_LOOP_TICKS)
                .activeTicks(activeTicks)
                .gamepads((p, t, g1, g2) -> {
                    phase[0] = p;
                    gamepads.apply(p, t, g1, g2);
                })
                .eachTick(dt -> {
                    sim.step(dt);
                    if (phase[0] != OpModePhase.ACTIVE) return;
                    r.balls.step(dt);
                    r.gateOpen.add(sim.gate.getPosition() == V2Constants.GATE_OPEN);
                    r.transfer.add(sim.transfer.getPower());
                    r.rpm.add(sim.shooterRpm());
                })
                .run();
        return r;
    }

    /** Y at tick 10; nothing else. */
    static Run volley(int pollen, boolean gated) {
        return run(pollen, gated, 400, (phase, tick, g1, g2) -> {
            if (phase == OpModePhase.ACTIVE) g1.y = tick >= 10 && tick < 13;
        });
    }

    static String launches(VolleyBalls b) {
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < b.launchRpm.size(); i++) {
            s.append(String.format(java.util.Locale.ROOT, "%s%.0f rpm at %.2f s", i == 0 ? "" : ", ",
                    b.launchRpm.get(i), b.launchTimeS.get(i)));
        }
        return s.toString();
    }

    /**
     * The old timed window: all 4 go in about 0.2 s and the flywheel cannot keep up, so the last
     * leaves well slower than the first (the robot: 3100 down to about 2750). This is what the gating
     * is for; with gating on, the next test's spread is a fraction of this.
     */
    @Test
    void ungatedTheLastPollenLeavesFarSlower() {
        Run r = volley(4, false);
        System.out.println("UNGATED (old timed window): " + launches(r.balls) + "; spread "
                + Math.round(r.balls.spreadRpm()) + " rpm");
        assertEquals(4, r.balls.launchRpm.size(), "all 4 went");
        // The robot: about 3100 down to about 2750 (300-450 rpm) with the motor at full power.
        assertTrue(r.balls.spreadRpm() >= 250 && r.balls.spreadRpm() <= 500,
                "the old window spreads the 4 as on the robot: " + r.balls.spreadRpm());
    }

    /**
     * Gated: each pollen is pushed only once the flywheel is back near its target, so all 4 leave
     * near it, and the volley takes a little longer.
     */
    @Test
    void gatedEveryPollenLeavesNearTheTarget() {
        Run r = volley(4, true);
        Run old = volley(4, false);
        double gatedS = r.balls.launchTimeS.get(3) - r.balls.launchTimeS.get(0);
        double oldS = old.balls.launchTimeS.get(3) - old.balls.launchTimeS.get(0);
        double openS = (r.lastOpen() - r.firstOpen() + 1) * DT;
        System.out.println("GATED: " + launches(r.balls) + "; spread " + Math.round(r.balls.spreadRpm())
                + " rpm; first to last " + String.format(java.util.Locale.ROOT, "%.2f s (old %.2f s), gate open %.2f s", gatedS, oldS, openS));
        assertEquals(4, r.balls.launchRpm.size(), "all 4 went");
        for (int i = 0; i < 4; i++) {
            assertEquals(TARGET, r.balls.launchRpm.get(i), GatedFeeder.TOLERANCE_RPM + 15.0,
                    "pollen " + (i + 1) + " leaves near the target");
        }
        assertTrue(r.balls.spreadRpm() < 100, "the 4 leave within 100 rpm of each other: " + r.balls.spreadRpm());
        assertTrue(r.balls.spreadRpm() < old.balls.spreadRpm() / 3, "a third of the old spread or less");
        assertTrue(gatedS < 1.2, "4 pollen in under 1.2 s: " + gatedS);
        assertTrue(r.lastOpen() < r.gateOpen.size() - 1, "the gate closed after the volley");
    }

    /** A flywheel that cannot get back to speed (target trimmed above the sim's top) never hangs a
     *  volley: each pollen goes after GatedFeeder.MAX_WAIT_S and the gate closes. */
    @Test
    void aFlywheelThatCannotRecoverNeverHangsTheVolley() {
        Run r = run(4, true, 600, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.dpad_right = tick < 50 && tick % 2 == 0;        // 25 trims of +50: 3150 -> 4400
            g1.y = tick >= 60 && tick < 63;
        });
        System.out.println("CANNOT RECOVER: " + launches(r.balls));
        assertEquals(4, r.balls.launchRpm.size(), "all 4 went anyway");
        double gaps = r.balls.launchTimeS.get(3) - r.balls.launchTimeS.get(0);
        // Three waits that all run out, each MAX_WAIT_S, plus the pushes.
        assertTrue(gaps >= 3 * GatedFeeder.MAX_WAIT_S, "each pollen waited the full MAX_WAIT_S: " + gaps);
        assertTrue(gaps <= 3 * (GatedFeeder.MAX_WAIT_S + GatedFeeder.FEED_PULSE_S + VolleyBalls.TRAVEL_S) + 0.1,
                "and no longer: " + gaps);
        assertTrue(r.firstOpen() > 0 && r.lastOpen() < r.gateOpen.size() - 1, "the gate opened and closed again");
    }

    /** Y again mid-volley cancels: the gate shuts, the transfer stops, the rest stay aboard. */
    @Test
    void ySecondPressCancelsMidVolley() {
        int[] firstOpen = {-1};
        Run r = run(4, true, 300, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.y = (tick >= 10 && tick < 13) || (firstOpen[0] > 0 && tick >= firstOpen[0] + 12 && tick < firstOpen[0] + 15);
        });
        // (The first-open tick is found afterwards; rerun with it known.)
        firstOpen[0] = r.firstOpen();
        Run c = run(4, true, 300, (phase, tick, g1, g2) -> {
            if (phase != OpModePhase.ACTIVE) return;
            g1.y = (tick >= 10 && tick < 13) || (tick >= firstOpen[0] + 12 && tick < firstOpen[0] + 15);
        });
        int cancelAt = firstOpen[0] + 14;
        assertTrue(c.balls.aboard() > 0, "pollen left aboard after the cancel: " + c.balls.aboard());
        for (int i = cancelAt + 3; i < c.gateOpen.size(); i++) {
            assertTrue(!c.gateOpen.get(i), "gate shut after the cancel, tick " + i);
            assertTrue(c.transfer.get(i) <= 0.0, "transfer not feeding after the cancel, tick " + i);
        }
    }
}
