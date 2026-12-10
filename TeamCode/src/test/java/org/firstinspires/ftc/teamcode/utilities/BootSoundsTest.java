package org.firstinspires.ftc.teamcode.utilities;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.firstinspires.ftc.ftccommon.external.SoundPlayingRobotMonitor;
import org.firstinspires.ftc.teamcode.R;
import org.junit.jupiter.api.Test;

/** BootSounds points the SDK's start-up and connect sounds at the team's WAVs, and nothing else. */
class BootSoundsTest {

    @Test
    void startUpAndConnectAreOursTheRestStayTheSdks() {
        int running = SoundPlayingRobotMonitor.soundRunning;
        int connect = SoundPlayingRobotMonitor.soundConnect;
        int disconnect = SoundPlayingRobotMonitor.soundDisconnect;
        int warning = SoundPlayingRobotMonitor.soundWarning;
        int error = SoundPlayingRobotMonitor.soundError;
        try {
            BootSounds.install(null);
            assertEquals(R.raw.biohors_startup, SoundPlayingRobotMonitor.soundRunning);
            assertEquals(R.raw.biohors_connect, SoundPlayingRobotMonitor.soundConnect);
            assertEquals(disconnect, SoundPlayingRobotMonitor.soundDisconnect);
            assertEquals(warning, SoundPlayingRobotMonitor.soundWarning);
            assertEquals(error, SoundPlayingRobotMonitor.soundError);
        } finally {
            // put the SDK's own ids back, so no other test sees ours
            SoundPlayingRobotMonitor.soundRunning = running;
            SoundPlayingRobotMonitor.soundConnect = connect;
        }
    }
}
