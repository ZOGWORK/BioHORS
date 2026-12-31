package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * The Comp TeleOp (V2TeleOp) for practice, easier on the battery (the team, 2026-12-24). Same
 * buttons, with these differences:
 *   - the drive motors coast instead of braking, so the robot rolls on when the sticks are let go;
 *   - the shooter idles until Y (or B's open gate), instead of holding full speed with pollen aboard;
 *   - the drive can be capped, V2Constants.PRACTICE_DRIVE_SCALE (no cap since 2026-12-29);
 *   - the left trigger outtakes at once, with no 1.5 s hold (the team, 2026-12-29);
 *   - B (either gamepad) opens and shuts the gate (the team, 2026-12-29).
 *   - the shooter speed follows the distance in MANUAL too, by a table for a hood that does not move
 *     (ShotTable.FIXED_HOOD_RPM; the team, 2026-12-31); the Regression line shows it.
 * Not for matches: shots take a spin-up longer and the robot stops later.
 */
@TeleOp(name = "🐝 V3 Testing TeleOp")
public class V3TestingTeleOp extends V2TeleOp {

    @Override
    protected boolean practice() {
        return true;
    }
}
