package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * The Comp TeleOp (V2TeleOp) plus the hive camera (the team, 2026-12-25). Same buttons, plus B, either
 * driver (the team, 2026-12-29; or a PS4 / PS5 pad's touchpad): localize from the camera now, sweeping for a
 * hive if none is in view; a long rumble says it worked, and pressing it again cancels. Three short rumbles:
 * it cannot, as the camera is not working (see the Hive line) or MANUAL is on. B never moves the gate here.
 * The camera on
 * the turret reads the tags under the hive, and:
 *   - keeps the turret on the cell by itself: it corrects the position AND the heading, so a wrong
 *     Pinpoint pose or a turret meshed a few teeth off is put right (vision/HiveLocalizer);
 *   - makes localizing optional: with no auto before it and no hold-X, the turret sweeps until it sees a
 *     hive, then knows where it is. With the Pinpoint dead it aims from the camera alone;
 *   - says which cell is up, and holds back READY when it has just seen that ours is down.
 * Hold X still resets at the reset corner, and MANUAL (double-tap X) still uses no camera at all.
 * With the camera missing or unplugged this is the Comp TeleOp. It asks for the camera whatever
 * V2Constants.HIVE_CAMERA_ENABLED says. NOT RUN ON A ROBOT YET: measure the mount first (docs/TUNING.md 8b).
 */
@TeleOp(name = "🐝 Camera TeleOp")
public class CameraTeleOp extends V2TeleOp {

    @Override
    protected boolean cameraAim() {
        return true;
    }
}
