package org.firstinspires.ftc.teamcode.utilities;

import static org.junit.jupiter.api.Assertions.assertFalse;

import org.horizon36596.simloop.fakehardware.FakeHardwareMap;
import org.junit.jupiter.api.Test;

/** RobotSounds off the robot: no Android context, so it loads nothing and every play is a no-op. */
class RobotSoundsTest {

    @Test
    void withNoAndroidContextEverySoundIsANoOp() {
        RobotSounds sounds = new RobotSounds(new FakeHardwareMap());
        sounds.preload();
        for (String name : RobotSounds.ALL) sounds.play(name);
        sounds.play("not_a_sound");
        assertFalse(sounds.loaded(), "a sound loaded with no Android context");
    }

    @Test
    void aNullHardwareMapIsANoOpToo() {
        RobotSounds sounds = new RobotSounds(null);
        sounds.preload();
        sounds.play(RobotSounds.READY);
        assertFalse(sounds.loaded());
    }
}
