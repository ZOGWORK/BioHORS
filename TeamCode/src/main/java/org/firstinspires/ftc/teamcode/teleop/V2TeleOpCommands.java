package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aim.ShotTable;
import org.firstinspires.ftc.teamcode.commands.V2Commands;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * V2TeleOp's button actions as Ivy commands, and the driver state they change (teleop only; the
 * shared factories are in commands/V2Commands). The OpMode schedules one on a button's press; the
 * loop reads the state back every loop (the turret, the shooter's target, the gate, telemetry, log).
 *
 * Timing, kept exactly as before the move to Ivy:
 *   - The button commands are instant: Ivy runs an instant command's action inside
 *     Scheduler.schedule(), so each acts at the point of the loop where its press is read, as the
 *     plain code did.
 *   - {@link #volley} wraps the Y {@link VolleySequence} with V2Commands.teleopVolley: its update
 *     runs inside Scheduler.execute(), which V2TeleOp calls AFTER robot.updateMechanisms(), where
 *     volley.update ran before, with this loop's shooter fault read before that update
 *     ({@link #shooterFault}).
 *   - The X reset's turret hold ends by time at the turret code ({@link #turretResetHolding()}), not
 *     when Scheduler.execute() next notices, so the turret lets go in the same loop as before.
 *
 * No numbers live here: every step, limit and time is read from V2TeleOp, V2Constants,
 * MechanismConstants or MainHorsTeleOp, where it keeps its provenance label.
 */
final class V2TeleOpCommands {

    // ----- The driver's state: changed by the commands, read by the loop -----
    /** MANUAL mode (double-tap X): the turret locked forward, gamepad1's left trigger aims the chassis. */
    boolean manual = false;
    /** Dpad down turned the shooter off. */
    boolean shooterOff = false;
    /** B's gate toggle (only with V2Constants.GATE_TOGGLE_ON_B, or in practice). */
    boolean gateToggledOpen = false;
    /** The shooter's full-speed rpm, trimmed by gamepad1's dpad left / right. */
    double fullRpm;
    /** fullRpm before any trim: with the shot table on, fullRpm - startRpm is the driver's trim. */
    private final double startRpm;
    /** The bumpers' turret nudge, degrees, + = left (CCW), like the turret's own degrees. */
    double nudgeDeg = 0.0;
    /** The hood's position (dpad up raises it; an X tap puts it back to the auto's). */
    double hoodPos = V2Constants.HOOD_AUTO_POS;   // the auto's shot angle, the lowest
    /** V3 Testing TeleOp: the speed follows the distance for a hood that does not move (ShotTable.FIXED_HOOD_RPM). */
    boolean fixedHoodTable = false;
    /** The Shot Lab's wheel speed for this loop, rpm, or NaN: today's (V2TeleOp sets it only with SHOT_MAP_ENABLED). */
    double mapRpm = Double.NaN;
    /** RegressionTeleOp: the hood servo's position, set by the bumpers. */
    double hoodServoPos = V2Constants.HOOD_POS_AT_25;
    /** RegressionTeleOp: the points saved so far, oldest first. */
    final List<String> points = new ArrayList<>();
    /** This loop's shooter encoder fault, read before the robot's update (the volley's ready reads it). */
    boolean shooterFault = false;

    /** This loop: nothing about the aim makes a volley wait (V2TeleOp). */
    boolean aimAllowsShot = true;

    final VolleySequence volleySequence = new VolleySequence();
    /** The Y volley. Scheduled while, and only while, the sequence is running (it finishes when the
     *  sequence is back to IDLE, in the same Scheduler.execute() that updated it). */
    final Command volley;

    private final BioHorsV2Robot robot;
    private final Gamepad gamepad1, gamepad2;
    private final ElapsedTime sinceTurretReset = new ElapsedTime();
    /** The X reset's turret hold: runs RESET_TURRET_HOLD_S after a reset. Requires the turret, so a
     *  second reset replaces it (and restarts the hold). */
    private final Command turretResetHold;

    V2TeleOpCommands(BioHorsV2Robot robot, Gamepad gamepad1, Gamepad gamepad2) {
        this.robot = robot;
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
        this.fullRpm = robot.shooter.getTargetRpm();
        this.startRpm = fullRpm;
        this.volley = V2Commands.teleopVolley(volleySequence,
                () -> !shooterFault && aimAllowsShot && robot.shooter.isAtTarget());
        this.turretResetHold = Commands.waitUntil(() -> !turretResetHolding()).requiring(robot.turret);
    }

    // ----- Shooter -----

    /** Y: start the volley (the flywheel back on: a volley needs it), or cancel the running one. */
    Command volleyToggle() {
        return Commands.instant(() -> {
            shooterOff = false;
            if (volley.isScheduled()) volley.cancel();   // its end presses the sequence: cancelled
            else volley.schedule();                      // its start presses the sequence: SPIN_UP
        });
    }

    /** Dpad down: shooter off / back on. Off also cancels a volley: it must not feed a stopped flywheel. */
    Command shooterOnOff() {
        return Commands.instant(() -> {
            shooterOff = !shooterOff;
            if (shooterOff) volley.cancel();
        });
    }

    /** Dpad left / right (gamepad1 only, as on V1): the full-speed rpm down / up a trim step. */
    Command trimRpm(int sign) {
        return Commands.instant(() -> fullRpm = sign < 0
                ? Math.max(0.0, fullRpm - MechanismConstants.SHOOTER_TRIM_STEP_RPM)
                : fullRpm + MechanismConstants.SHOOTER_TRIM_STEP_RPM);
    }

    /** The full speed for a shot from this far (NaN: no pose): the shot table's plus the driver's dpad
     *  trim, or fullRpm with the table off. */
    double fullRpmAt(double distanceIn) {
        // Read every loop, so a new target typed into Panels applies at once, with the driver's trim kept.
        // The Shot Lab's speed, when V2TeleOp found one for this loop (only with V2Constants.SHOT_MAP_ENABLED).
        double base = !Double.isNaN(mapRpm) ? mapRpm : V2Constants.SHOT_TABLE_ENABLED ? (fixedHoodTable ? ShotTable.fixedHoodRpmAt(distanceIn) : ShotTable.rpmAt(distanceIn))
                : MechanismConstants.V2_SHOOTER.targetRpm;
        return Math.max(0.0, base + fullRpm - startRpm);
    }

    // ----- RegressionTeleOp's -----

    /** Dpad left / right there: the speed a RegressionTeleOp.RPM_STEP down / up. */
    Command stepRpm(int sign) {
        return Commands.instant(() -> fullRpm = Math.max(0.0, fullRpm + sign * RegressionTeleOp.RPM_STEP));
    }

    /** A bumper there: the hood servo a RegressionTeleOp.HOOD_STEP down (-1) / up (+1), within HOOD_REACH. */
    Command stepHoodServo(int sign) {
        return Commands.instant(() -> {
            double lo = Math.max(0.0, V2Constants.HOOD_POS_AT_25 - RegressionTeleOp.HOOD_REACH);
            double hi = Math.min(1.0, V2Constants.HOOD_POS_AT_25 + RegressionTeleOp.HOOD_REACH);
            hoodServoPos = Math.max(lo, Math.min(hi, hoodServoPos + sign * RegressionTeleOp.HOOD_STEP));
        });
    }

    /** Dpad up there: keep this distance, speed and hood. With no pose there is no distance: three short rumbles. */
    Command savePoint(double distanceIn, boolean poseOk) {
        return Commands.instant(() -> {
            if (!poseOk || Double.isNaN(distanceIn)) {
                gamepad1.rumbleBlips(3);
                return;
            }
            points.add(String.format(Locale.ROOT, "%.1f in: %.0f rpm, hood %.3f", distanceIn,
                    fullRpmAt(Double.NaN), hoodServoPos));
            gamepad1.rumble(200);
        });
    }

    /** Dpad up: the hood a step higher. */
    Command hoodUp() {
        return Commands.instant(() -> hoodPos = Math.min(1.0, hoodPos + V2Constants.HOOD_TELEOP_STEP));
    }

    // ----- Gate and flower bar -----

    /** B: the gate toggle (V2TeleOp schedules it only with V2Constants.GATE_TOGGLE_ON_B on, or in practice). */
    Command gateToggle() {
        return Commands.instant(() -> gateToggledOpen = !gateToggledOpen);
    }

    /** Gamepad1's A: the flower bar down / stowed. Requires the bar (nothing with no bar). */
    Command flowerBarToggle() {
        if (robot.flowerBar == null) return Commands.instant(() -> { });
        return Commands.instant(robot.flowerBar::toggle).requiring(robot.flowerBar);
    }

    // ----- Turret -----

    /** A bumper: the turret's nudge a step left (+1) / right (-1), up to TURRET_NUDGE_MAX_DEG. */
    Command nudge(int sign) {
        return Commands.instant(() -> nudgeDeg = sign > 0
                ? Math.min(V2TeleOp.TURRET_NUDGE_MAX_DEG, nudgeDeg + V2TeleOp.TURRET_NUDGE_STEP_DEG)
                : Math.max(-V2TeleOp.TURRET_NUDGE_MAX_DEG, nudgeDeg - V2TeleOp.TURRET_NUDGE_STEP_DEG));
    }

    /** True while the turret holds forward after an X reset (RESET_TURRET_HOLD_S, read live). */
    boolean turretResetHolding() {
        return turretResetHold.isScheduled() && sinceTurretReset.seconds() < V2TeleOp.RESET_TURRET_HOLD_S;
    }

    // ----- X -----

    /** An X press that is not a double tap: the hood back down to the auto's setting. (V2TeleOp
     *  times the hold that makes it a reset.) */
    Command xTap() {
        return Commands.instant(() -> hoodPos = V2Constants.HOOD_AUTO_POS);
    }

    /** X double-tap: MANUAL on / off. Two short rumbles going in, one long coming out. */
    Command manualToggle() {
        return Commands.instant(() -> {
            manual = !manual;
            robot.turret.retry();       // let go by the jam guard: one more try
            if (manual) {
                gamepad1.rumbleBlips(2);
                gamepad2.rumbleBlips(2);
            } else {
                gamepad1.rumble(600);
                gamepad2.rumble(600);
            }
        });
    }

    /**
     * X held RESET_HOLD_S: the nudge clears, the lights hold BLUE (LIGHT_RESET_HOLD_S), the turret
     * holds forward for RESET_TURRET_HOLD_S, a short rumble. V2TeleOp snaps the pose itself (the
     * localizer and the pose guards are the loop's).
     */
    Command reset() {
        return Commands.instant(() -> {
            nudgeDeg = 0.0;
            robot.turret.retry();       // let go by the jam guard: one more try
            robot.lights.showResetBlue();
            sinceTurretReset.reset();   // the turret's own hold, not the light's 5 s
            turretResetHold.schedule(); // requires the turret: replaces a hold still running
            gamepad1.rumble(120);
            gamepad2.rumble(120);
        });
    }
}
