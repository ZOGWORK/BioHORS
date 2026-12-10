package org.firstinspires.ftc.teamcode.utilities;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.IndicatorLights;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.horizon36596.simloop.fakehardware.FakeServo;
import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.List;

/** The INIT startup show: its sounds in order and the lights' boot sweep, on a 50 Hz INIT loop. */
class StartupShowTest {

    final FakeServo left = new FakeServo(), right = new FakeServo();
    final IndicatorLights lights = new IndicatorLights(left, right);
    final RobotSounds silent = new RobotSounds(null);   // no Android context: the show still records

    /** Runs INIT from 0 to endS; the check verdict is ok before flipAtS and !ok after. */
    StartupShow run(boolean fromAuto, double endS, boolean ok, double flipAtS) {
        StartupShow show = new StartupShow(lights, silent, fromAuto);
        for (int i = 0; i * 0.02 <= endS; i++) {
            double t = i * 0.02;
            show.update(t, t < flipAtS ? ok : !ok, Alliance.BLUE);
        }
        return show;
    }

    @Test
    void powerUpThenHandshakeThenTheVerdictOnce() {
        StartupShow show = run(true, 10.0, true, 99);
        assertEquals(List.of(RobotSounds.POWER_UP, RobotSounds.HANDSHAKE, RobotSounds.READY), show.played());
    }

    @Test
    void noHandshakeWithoutAnAutoPoseAndAFailingCheckSoundsTheError() {
        StartupShow show = run(false, 10.0, false, 99);
        assertEquals(List.of(RobotSounds.POWER_UP, RobotSounds.ERROR), show.played());
    }

    @Test
    void aFixedCheckSoundsReadyOnce() {
        StartupShow show = run(false, 10.0, false, 5.0);
        assertEquals(Arrays.asList(RobotSounds.POWER_UP, RobotSounds.ERROR, RobotSounds.READY), show.played());
    }

    @Test
    void lightsSweepLeftRightBothOffThenTheAllianceColour() {
        StartupShow show = new StartupShow(lights, silent, false);
        double w = V2Constants.LIGHT_WHITE, off = V2Constants.LIGHT_OFF;
        double[][] expect = {{0.1, w, off}, {0.4, off, w}, {0.8, w, w}, {1.1, off, off}, {2.0, V2Constants.LIGHT_BLUE, V2Constants.LIGHT_BLUE}};
        for (double[] e : expect) {
            show.update(e[0], true, Alliance.BLUE);
            assertEquals(e[1], left.getPosition(), 1e-9, "left at " + e[0] + " s");
            assertEquals(e[2], right.getPosition(), 1e-9, "right at " + e[0] + " s");
        }
        // After PLAY the match colours take back over.
        lights.update(false);
        assertEquals(V2Constants.LIGHT_PURPLE, left.getPosition(), 1e-9);
    }
}
