package org.firstinspires.ftc.teamcode.utilities;

import android.content.Context;

import com.qualcomm.ftccommon.SoundPlayer;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

import java.util.HashMap;
import java.util.Map;

/**
 * The V2 robot's sounds: WAVs in res/raw, through the SDK's SoundPlayer. NONE PLAY IN A MATCH
 * (the team, 2026-12-09): the startup show in INIT (StartupShow: power-up, the pre-match check's
 * verdict, the pose handshake) and the pit check (opmodes/SystemsCheck). The OpModes call
 * {@link #stopAll()} at PLAY so nothing carries into the match. Sounds are preloaded in INIT.
 *
 * Never throws and never stops the OpMode: with V2Constants.SOUNDS_ON off, with no Android context
 * (the SimLoop tests' hardware map has none), or when a sound is missing or fails, it does nothing.
 */
public class RobotSounds {

    public static final String POWER_UP = "robot_power_up";
    public static final String READY = "robot_ready_lock";
    public static final String ERROR = "robot_error";
    public static final String HANDSHAKE = "robot_chatter";
    public static final String SERVO = "robot_servo_whir";
    public static final String SHOOT = "robot_shoot";
    public static final String GATE = "robot_gate_hiss";
    public static final String POWER_DOWN = "robot_power_down";

    static final String[] ALL = {POWER_UP, READY, ERROR, HANDSHAKE, SERVO, SHOOT, GATE, POWER_DOWN};

    private final Context context;
    private final Map<String, Integer> ids = new HashMap<>();

    public RobotSounds(HardwareMap hardwareMap) {
        context = V2Constants.SOUNDS_ON && hardwareMap != null ? hardwareMap.appContext : null;
    }

    /** Looks up and preloads every sound. Call once in INIT. */
    public void preload() {
        if (context == null) return;
        for (String name : ALL) {
            try {
                int id = context.getResources().getIdentifier(name, "raw", context.getPackageName());
                if (id != 0 && SoundPlayer.getInstance().preload(context, id)) ids.put(name, id);
            } catch (Exception e) {
                // a missing or broken sound is left out; the rest still play
            }
        }
    }

    /** Plays a preloaded sound by name; does nothing if it is not loaded. */
    public void play(String name) {
        Integer id = ids.get(name);
        if (context == null || id == null) return;
        try {
            SoundPlayer.getInstance().startPlaying(context, id);
        } catch (Exception e) {
            // a sound must never stop the OpMode
        }
    }

    /** Stops every sound still playing (at PLAY: no sound in a match). */
    public void stopAll() {
        if (context == null) return;
        try {
            SoundPlayer.getInstance().stopPlayingAll();
        } catch (Exception e) {
            // a sound must never stop the OpMode
        }
    }

    /** True if at least one sound loaded (false in the sim and with SOUNDS_ON off). */
    public boolean loaded() {
        return !ids.isEmpty();
    }
}
