package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;
import org.firstinspires.ftc.teamcode.utilities.Edge;
import org.firstinspires.ftc.teamcode.utilities.EndgameAlerts;

/**
 * V2TeleOp's cues to the drivers: the rumbles and the indicator lights.
 *
 * Rumbles, on both gamepads:
 *   - the shooter fault latching, or the turret's servo let go (TurretGuard): one long LEFT-side rumble (unlike every other cue);
 *   - READY: a short one, at most once every V2TeleOp.READY_CUE_COOLDOWN_S;
 *   - four pollen aboard (FULL): a short one;
 *   - Y with the robot facing away from the hive: four blips, and no shot;
 *   - the endgame starting: three blips; FINAL_WARNING_S before the end: one long one.
 * Lights: steady green only when READY with four aboard and no volley running (the team,
 * 2026-12-14); an aimed volley that fired at speed goes green, purple, green...; red on a fault; the
 * park blink at the end (IndicatorLights decides between them).
 *
 * The shooter-fault cue runs where the loop reads the fault, before the feed; the others after the
 * robot's update, so a loop's rumbles reach the gamepads in the order they always did.
 */
final class DriverCues {
    private final BioHorsV2Robot robot;
    private final Gamepad gamepad1, gamepad2;
    private final Edge fault = new Edge(false);
    private final Edge turretJam = new Edge(false);
    private final Edge ready = new Edge(false);
    private final Edge full = new Edge(false);
    private final ElapsedTime sinceReadyCue = new ElapsedTime();
    private boolean readyCued = false;
    private final EndgameAlerts alerts = new EndgameAlerts();

    DriverCues(BioHorsV2Robot robot, Gamepad gamepad1, Gamepad gamepad2) {
        this.robot = robot;
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
    }

    /** The shooter fault, read this loop: a long left-side rumble as it latches. */
    void shooterFault(boolean shooterFault) {
        if (fault.rose(shooterFault)) {
            gamepad1.rumble(1.0, 0.0, 1000);   // left side only: unlike every other cue
            gamepad2.rumble(1.0, 0.0, 1000);
        }
    }

    /** Y was refused, or a volley stopped: the robot faces away from the hive. Four quick rumbles, unlike the rest. */
    void facingAway() {
        gamepad1.rumbleBlips(4);
        gamepad2.rumbleBlips(4);
    }

    /**
     * After the robot's update: the READY, FULL and endgame rumbles, the shot blink and the lights.
     *
     * @param ready         READY this loop
     * @param fullAboard    four pollen aboard (IntakeCurrentSensor)
     * @param aimedVolley   a volley that fired at speed is firing, aimed at the hive
     * @param volleyRunning a Y volley is running
     * @param shooterFault  the shooter's encoder fault
     * @param poseOk        the pose is good enough for READY
     * @param matchTimeS    seconds since PLAY
     */
    void update(boolean ready, boolean fullAboard, boolean aimedVolley, boolean volleyRunning,
                boolean shooterFault, boolean poseOk, double matchTimeS) {
        if (turretJam.rose(robot.turret.jammed())) {
            gamepad1.rumble(1.0, 0.0, 1000);
            gamepad2.rumble(1.0, 0.0, 1000);
        }
        if (this.ready.rose(ready) && (!readyCued || sinceReadyCue.seconds() >= V2TeleOp.READY_CUE_COOLDOWN_S)) {
            gamepad1.rumble(200);
            gamepad2.rumble(200);
            sinceReadyCue.reset();
            readyCued = true;
        }
        if (full.rose(fullAboard)) {
            gamepad1.rumble(300);
            gamepad2.rumble(300);
        }
        EndgameAlerts.Cue cue = alerts.update(matchTimeS);
        if (cue == EndgameAlerts.Cue.ENDGAME) {   // rumbles only; the lights blink in the last 10 s
            gamepad1.rumbleBlips(3);
            gamepad2.rumbleBlips(3);
        } else if (cue == EndgameAlerts.Cue.FINAL_WARNING) {
            gamepad1.rumble(800);
            gamepad2.rumble(800);
        }
        // The light: steady green only when READY with four pollen aboard (the team, 2026-12-14),
        // and green and purple in turn while an aimed volley fires (the team, 2026-12-31).
        robot.lights.setShotBlink(aimedVolley);
        boolean greenReady = ready && fullAboard && !volleyRunning;
        robot.lights.updateTeleop(greenReady, shooterFault, !poseOk, EndgameAlerts.remainingS(matchTimeS));
    }
}
