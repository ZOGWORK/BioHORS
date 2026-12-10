package org.firstinspires.ftc.teamcode.utilities;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.IndicatorLights;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The V2 robot's startup in INIT (V2TeleOp, TwoTipV2Auto), never in a match:
 *   0 s ............ robot_power_up, and the lights boot: left white, right white, both white, off
 *   BOOT_S on ...... both lights the alliance colour (red / blue)
 *   HANDSHAKE_AT_S . robot_chatter once, if the pose came from the auto (PoseHandoff)
 *   CHECK_AT_S ..... the pre-match check's verdict: robot_ready_lock if all pass, robot_error if
 *                    not; again if the verdict changes (a fix gives ready_lock), at most every
 *                    CHECK_REPEAT_S
 * Call {@link #update} every INIT loop with the seconds since INIT; at PLAY the OpMode stops every
 * sound (RobotSounds.stopAll) and the lights go back to their match colours.
 */
public class StartupShow {

    /** Boot sweep steps, seconds from INIT. SET BY HAND (2026-12-09): about the power-up sound's 1.4 s. */
    public static double LEFT_WHITE_S = 0.3, RIGHT_WHITE_S = 0.6, BOTH_WHITE_S = 1.0, BOOT_S = 1.2;
    /** SET BY HAND: the handshake after the power-up sound, the verdict after the handshake. */
    public static double HANDSHAKE_AT_S = 1.5, CHECK_AT_S = 2.2;
    /** A changed verdict sounds again at most this often, seconds. SET BY HAND. */
    public static double CHECK_REPEAT_S = 1.0;

    private final IndicatorLights lights;
    private final RobotSounds sounds;
    private final boolean poseFromAuto;
    private final List<String> played = new ArrayList<>();
    private boolean started = false, handshook = false;
    private Boolean verdict = null;   // the last verdict sounded
    private double verdictAtS = 0.0;

    public StartupShow(IndicatorLights lights, RobotSounds sounds, boolean poseFromAuto) {
        this.lights = lights;
        this.sounds = sounds;
        this.poseFromAuto = poseFromAuto;
    }

    /** One INIT loop: tS seconds since INIT, the pre-match check's verdict, the alliance. */
    public void update(double tS, boolean checkOk, Alliance alliance) {
        if (!started) {
            started = true;
            play(RobotSounds.POWER_UP);
        }
        double w = V2Constants.LIGHT_WHITE, off = V2Constants.LIGHT_OFF;
        if (tS < LEFT_WHITE_S) lights.showSides(w, off);
        else if (tS < RIGHT_WHITE_S) lights.showSides(off, w);
        else if (tS < BOTH_WHITE_S) lights.showSides(w, w);
        else if (tS < BOOT_S) lights.showSides(off, off);
        else {
            double c = alliance == Alliance.BLUE ? V2Constants.LIGHT_BLUE : V2Constants.LIGHT_RED;
            lights.showSides(c, c);
        }
        if (poseFromAuto && !handshook && tS >= HANDSHAKE_AT_S) {
            handshook = true;
            play(RobotSounds.HANDSHAKE);
        }
        if (tS >= CHECK_AT_S && (verdict == null
                || (verdict != checkOk && tS - verdictAtS >= CHECK_REPEAT_S))) {
            verdict = checkOk;
            verdictAtS = tS;
            play(checkOk ? RobotSounds.READY : RobotSounds.ERROR);
        }
    }

    /** Every sound asked for so far, in order (tests read it; the sim has no speaker). */
    public List<String> played() {
        return Collections.unmodifiableList(played);
    }

    private void play(String name) {
        played.add(name);
        sounds.play(name);
    }
}
