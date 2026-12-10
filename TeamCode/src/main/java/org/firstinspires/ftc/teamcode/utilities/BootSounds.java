package org.firstinspires.ftc.teamcode.utilities;

import android.content.Context;

import org.firstinspires.ftc.ftccommon.external.OnCreate;
import org.firstinspires.ftc.ftccommon.external.SoundPlayingRobotMonitor;
import org.firstinspires.ftc.teamcode.R;

/**
 * The team's own sounds for the two the SDK already plays by itself: the robot coming up and
 * running, and a Driver Station connecting. Nothing else: no OpMode plays a sound (the team,
 * 2026-12-09). Disconnect, warning and error stay the SDK's.
 *
 * The SDK calls this once, at the end of the Robot Controller app's onCreate; SoundPlayingRobotMonitor
 * reads these ids each time it plays, so setting them here is enough. The WAVs are in res/raw.
 */
public final class BootSounds {

    private BootSounds() {
    }

    @OnCreate
    public static void install(Context context) {
        SoundPlayingRobotMonitor.soundRunning = R.raw.biohors_startup;
        SoundPlayingRobotMonitor.soundConnect = R.raw.biohors_connect;
    }
}
