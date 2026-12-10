package org.firstinspires.ftc.teamcode.utilities;

import android.content.Context;

import com.qualcomm.ftccommon.SoundPlayer;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

import java.util.HashMap;
import java.util.Map;

/**
 * Sound cues for V2TeleOp, played next to its rumbles: WAVs in res/raw, through the SDK's
 * SoundPlayer. Sounds are preloaded in INIT so the first play does not lag a loop.
 *
 * Never throws and never stops the OpMode: with V2Constants.SOUNDS_ON off, with no Android context
 * (the SimLoop tests' hardware map has none), or when a sound is missing or fails, it does nothing.
 */
public class RobotSounds {

    public static final String POWER_UP = "robot_power_up";
    public static final String READY = "robot_ready_lock";
    public static final String FULL = "robot_full_load";
    public static final String ERROR = "robot_error";
    public static final String RESET = "robot_chatter";
    public static final String ENDGAME = "robot_endgame_alarm";
    public static final String FINAL_WARNING = "robot_scan";
    public static final String LOW_BATTERY = "robot_low_battery";

    static final String[] ALL = {POWER_UP, READY, FULL, ERROR, RESET, ENDGAME, FINAL_WARNING, LOW_BATTERY};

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

    /** True if at least one sound loaded (false in the sim and with SOUNDS_ON off). */
    public boolean loaded() {
        return !ids.isEmpty();
    }
}
