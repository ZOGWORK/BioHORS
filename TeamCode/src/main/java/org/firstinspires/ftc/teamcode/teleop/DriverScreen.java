package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.PoseSanity;
import org.firstinspires.ftc.teamcode.aim.ShotTable;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeCurrentSensor;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.utilities.Edge;
import org.firstinspires.ftc.teamcode.utilities.EndgameAlerts;
import org.firstinspires.ftc.teamcode.utilities.LowBatteryWarning;
import org.firstinspires.ftc.teamcode.utilities.RlogTelemetry;

import java.util.Locale;

/**
 * V2TeleOp's Driver Station screen (the team, 2026-12-17: "very crowded"): Shot, Pollen, Shooter,
 * Distance, Turret and only the problems; gamepad1's back shows the calibration details. Rebuilt
 * every V2TeleOp.TELEMETRY_PERIOD_S, not every loop: the Driver Station only shows a new screen
 * every 250 ms, so building one every loop costs loop time for nothing. Everything is in the log.
 */
final class DriverScreen {
    private final Telemetry telemetry;
    private final BioHorsV2Robot robot;
    private final V2TeleOpCommands cmds;
    private final PoseSanity poseSanity;
    private final MainHorsTeleOp.LoopTimes loopTimes;
    private final LowBatteryWarning battery;
    private final Edge back;
    private boolean showDetails = false;
    private final ElapsedTime sinceScreen = new ElapsedTime();

    DriverScreen(Telemetry telemetry, BioHorsV2Robot robot, V2TeleOpCommands cmds, PoseSanity poseSanity,
                 MainHorsTeleOp.LoopTimes loopTimes, LowBatteryWarning battery, boolean backAtPlay) {
        this.telemetry = telemetry;
        this.robot = robot;
        this.cmds = cmds;
        this.poseSanity = poseSanity;
        this.loopTimes = loopTimes;
        this.battery = battery;
        this.back = new Edge(backAtPlay);
    }

    /** Once a loop: back toggles the details; the screen is rebuilt when it is due. */
    void update(boolean backNow, TeleopFrame f) {
        if (back.rose(backNow)) showDetails = !showDetails;
        if (sinceScreen.seconds() < V2TeleOp.TELEMETRY_PERIOD_S - 1e-9) return;
        sinceScreen.reset();
        VolleySequence volley = cmds.volleySequence;

        if (f.findingShots) {
            telemetry.addLine(cmds.manual ? "====  FINDING SHOTS (turret locked forward)  ====" : "====  FINDING SHOTS (turret aiming)  ====");
            telemetry.addData("Now", "%s: %.0f rpm, hood %s", !f.poseOk || Double.isNaN(f.distanceIn) ? "NO POSITION (hold X at the reset spot)"
                    : String.format(Locale.ROOT, "%.1f in", f.distanceIn), cmds.fullRpmAt(Double.NaN),
                    robot.hood == null ? "none in the config" : String.format(Locale.ROOT, "%.3f", cmds.hoodServoPos));
            telemetry.addLine("  dpad left / right = rpm, bumpers = hood, dpad up = save this point");
            if (cmds.manual) telemetry.addLine("  hold left trigger: the chassis faces the cell");
            for (int i = 0; i < cmds.points.size(); i++) telemetry.addLine("  " + (i + 1) + ") " + cmds.points.get(i));
        } else if (cmds.manual) {
            telemetry.addLine("========  MANUAL (turret locked forward)  ========");
            telemetry.addLine(!f.leftTriggerHeld ? "  hold left trigger: the chassis faces the cell; double-tap X: turret mode"
                    : f.poseOk ? "  auto-aim: turning to the cell"
                    : "  auto-aim off: bad pose (" + poseProblem(f.poseUsable) + "), aim by hand");
        }
        if (f.matchS - f.facingAwayAtS < 3.0) {
            telemetry.addLine("########  NO SHOT: facing away from the hive  ########");
            telemetry.addLine("  hold left trigger to face it, then Y. Wrong? hold X at the reset spot");
        }
        if (robot.turret.jammed()) {
            telemetry.addLine("########  TURRET JAMMED: its servo is OFF  ########");
            telemetry.addLine("  clear it, then hold X at the reset spot (or double-tap X) to try again");
        }
        telemetry.addData("Shot", shotLine(f));
        // The speed the distance gives, and what the drivers added to it (the wheel itself may be idling).
        String speed = "";
        if (!Double.isNaN(f.regressionRpm)) {
            speed = String.format(Locale.ROOT, " -> %.0f rpm%s", f.regressionRpm,
                    cmds.rpmOffset() == 0.0 ? "" : String.format(Locale.ROOT, " (%+.0f yours)", cmds.rpmOffset()));
            if (!f.poseOk || f.distanceIn > ShotTable.FARTHEST_SHOT_IN) {
                telemetry.addLine("POSITION LOST" + speed + ": hold X at the reset spot");
            }
        }

        Boolean aboard = robot.pollenAboard.loaded();
        telemetry.addData("Pollen", "%s%s", robot.intakeFull.isFull() ? "FULL (4)"
                : aboard == null ? "not known yet (run the intake)" : aboard ? "some aboard" : "none",
                f.probing ? ", checking" : "");
        telemetry.addData("Shooter", "%.0f / %.0f rpm", robot.shooter.getCurrentRpm(), robot.shooter.getTargetRpm());
        // For the team's distance -> rpm table: from the turret pivot to the target cell's aim point.
        telemetry.addData("Distance", Double.isNaN(f.distanceIn) ? "no pose"
                : String.format(Locale.ROOT, "%.1f in (%s %s)%s", f.distanceIn, f.alliance, f.cell, speed));
        telemetry.addData("Turret", "%+.0f deg%s", robot.turret.estimatedAngleDeg(),
                f.nudgeDeg == 0.0 ? "" : String.format(Locale.ROOT, "  (nudged %+.0f)", f.nudgeDeg));
        if (f.hive != null) telemetry.addData("Hive", hiveLine(f));
        String gate = f.firing ? "OPEN (Y volley)"
                : f.bGateOpen ? (f.shooterFault ? "OPEN (B, shooter fault ignored)" : "OPEN (B)")
                : f.shooterFault && (f.gateToggledOpen || volley.running()) ? "SHUT (shooter fault)"
                : volley.running() ? "Y volley: spinning up" : "closed";
        if (f.findingShots) {   // on the Now line
        } else if (V2Constants.SHOT_TABLE_ENABLED && (showDetails || robot.hood == null)) {   // it follows the distance (aim/ShotTable)
            telemetry.addData("Hood", robot.hood == null ? "none in the config" : String.format(Locale.ROOT,
                    "%.1f deg from the distance", robot.getHoodDeg()));
        } else if (V2Constants.HOOD_ENABLED && !V2Constants.SHOT_TABLE_ENABLED) {      // a fitted hood is the driver's to move
            telemetry.addData("Hood", robot.hood == null ? "none in the config" : String.format(Locale.ROOT,
                    "%.2f (dpad up = higher, X = back down)", cmds.hoodPos));
        }
        // Problems show on the driver's screen whatever the view.
        if (showDetails || !gate.equals("closed")) telemetry.addData("Gate", gate);
        if (robot.shooter.secondMotorFault()) {
            telemetry.addData("Shooter 2", "OFF: it fights the first motor (check V2Constants.SHOOTER_2_DIRECTION)");
        }
        if (robot.flowerBar == null) telemetry.addData("Flower bar", "MISSING: " + robot.flowerBarMissing);
        if (!showDetails && !RlogTelemetry.isRunning() && RlogTelemetry.lastError() != null) {   // details shows its own Log line
            telemetry.addData("Log", "OFF: " + RlogTelemetry.lastError());
        }

        if (showDetails) {
            details(f);
        } else {
            telemetry.addLine("(back: details)");
        }
        telemetry.update();
    }

    /** The Shot line: why it can or cannot shoot, then the endgame, bar, loop and battery notes. */
    private String shotLine(TeleopFrame f) {
        String shot = f.shooterFault ? "SHOOTER FAULT: its encoder is not reading, no firing (check the encoder cable)"
                : cmds.shooterOff ? "shooter OFF (dpad down to turn it on)"
                : cmds.manual ? (f.ready ? "READY (manual: aim by chassis)" : f.fullSpeed ? "spinning up (manual)" : "idle (manual)")
                : f.searching ? "LOOKING FOR THE HIVE: drive near it, or "
                        + (f.hiveLocalizer.relocalizing() ? "B to cancel" : "hold X at the reset spot")
                : f.cellDown ? "THIS CELL IS DOWN: shoot from the " + f.cell.other() + " side"
                : !f.poseOk ? (f.turretPoseOk ? "POSE SUSPECT: turret still aiming from it, no READY ("
                        : "POSE INVALID: turret holding (") + poseProblem(f.poseUsable) + ")"
                : !f.reachable ? "OUT OF TURRET RANGE: turn the robot"
                : f.ready ? "READY" : f.fullSpeed ? "spinning up / turning" : "idle (no pollen)";
        if (f.leftS <= EndgameAlerts.ENDGAME_S) {
            shot += String.format(Locale.ROOT, " | ENDGAME %.0f s", Math.max(0.0, Math.ceil(f.leftS)));
        }
        if (f.barDown) shot += " | BAR DOWN: slow";
        if (loopTimes.hasSample() && loopTimes.averageMs() > MainHorsTeleOp.SLOW_LOOP_MS) {
            shot += String.format(Locale.ROOT, " | SLOW LOOP %.0f ms", loopTimes.averageMs());
        }
        if (battery.low()) shot += String.format(Locale.ROOT, " | LOW BATTERY %.1f V", battery.volts());
        return shot;
    }

    /** The Hive line: which cell of our hive the camera last saw up, or why it sees nothing. */
    private static String hiveLine(TeleopFrame f) {
        if (!f.hiveCamera.working()) return "camera " + f.hiveCamera.status();
        // Tags in view that cannot be used: usually the mount numbers (docs/TUNING.md 8b).
        if (f.searching && !f.hive.lastReject().isEmpty()) return "sees tags, not used: " + f.hive.lastReject();
        FieldTargets.Cell up = f.hive.upCell(f.alliance);
        return up == null ? "not seen yet"
                : String.format(Locale.ROOT, "%s up (seen %.0f s ago)", up, f.hive.upAgeS(f.alliance, f.matchS));
    }

    /** The calibration details, under gamepad1's back. */
    private void details(TeleopFrame f) {
        telemetry.addLine("---- details (back: hide) ----");
        if (!V2Constants.HOOD_ENABLED && !V2Constants.SHOT_TABLE_ENABLED) telemetry.addData("Hood", "off (removed, V2Constants.HOOD_ENABLED)");
        if (robot.flowerBar != null) telemetry.addData("Flower bar", robot.flowerBar.position().name());
        telemetry.addData("Intake amps", "%.2f (full at %.2f)", robot.intakeFull.amps(),
                IntakeCurrentSensor.thresholdAmps());
        telemetry.addData("Transfer speed", "%.2f of empty (loaded under %.2f)",
                robot.pollenAboard.speedFraction(), V2Constants.TRANSFER_LOADED_SPEED_FRACTION);
        telemetry.addData("Turret cmd", "%.1f deg (est %.1f)", robot.turret.commandDeg(),
                robot.turret.estimatedAngleDeg());
        telemetry.addData("Turret real", Double.isNaN(robot.turret.measuredDeg()) ? "no position wire (jam protection off)"
                : String.format(Locale.ROOT, "%.1f deg", robot.turret.measuredDeg()));
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg%s", f.pose.x(), f.pose.y(),
                Math.toDegrees(f.pose.heading()), f.poseOk ? "" : "  INVALID");
        telemetry.addData("Pinpoint", robot.pinpointStatusText());
        if (f.hive != null) {
            telemetry.addData("Hive camera", "%s, %d fixes%s", f.hiveCamera.status(), f.hive.fixes(),
                    f.hive.lastReject().isEmpty() ? "" : ", last not used: " + f.hive.lastReject());
            if (f.hiveLocalizer != null) telemetry.addData("Hive correction", "Pinpoint turned %+.1f deg, turret %+.1f deg (camera pose %s)",
                    Math.toDegrees(f.hiveLocalizer.turnRad()), f.hiveLocalizer.trimDeg(), f.hiveLocalizer.tracking() ? "live" : "not live");
            else telemetry.addData("Hive correction", "x %+.1f  y %+.1f in, turret %+.1f deg", f.hive.offsetXIn(),
                    f.hive.offsetYIn(), f.hive.trimDeg());
            // Robot still, hive at rest: copy these into V2Constants.HIVE_CAMERA_PITCH_UP_DEG / _UP_IN.
            telemetry.addData("Hive camera mount", "pitch %.1f (set %.1f), height %.1f (set %.1f), roll %.1f",
                    f.hive.seenPitchDeg(), V2Constants.HIVE_CAMERA_PITCH_UP_DEG, f.hive.seenHeightIn(),
                    V2Constants.HIVE_CAMERA_UP_IN, f.hive.seenRollDeg());
        }
        telemetry.addData("Loop", loopTimes.hasSample()
                ? String.format(Locale.ROOT, "%.0f ms (avg %.0f, max %.0f)", loopTimes.lastMs(),
                        loopTimes.averageMs(), loopTimes.peakMs())
                : "-- ms");
        telemetry.addData("Log", RlogTelemetry.isRunning()
                ? (RlogTelemetry.LIVE_SERVER ? "recording, live on port 5800" : "recording (live off)")
                : RlogTelemetry.lastError() != null ? "OFF: " + RlogTelemetry.lastError() : "off");
    }

    /** Why the pose is not used, in words for the Shot line. */
    private String poseProblem(boolean usable) {
        if (!robot.pinpointReady()) return "Pinpoint " + robot.pinpointStatusText();
        if (!usable) return "the pose is not a number";
        return poseSanity.fault() + ": hold X at the reset spot";
    }
}
