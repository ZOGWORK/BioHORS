package org.firstinspires.ftc.teamcode.utilities;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.robot.BioHorsRobot;
import org.firstinspires.ftc.teamcode.robot.BioHorsV2Robot;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * A pass/fail list for INIT, before PLAY: what the drive team can still fix on the field. Each line
 * starts "OK" or "!!". Shown by the teleop and both autos.
 *
 * Checks: the Pinpoint is READY; the battery is at MIN_START_V or more; each shooter's encoder reads
 * (about) zero with the wheel at rest (a noisy or spinning reading is a wiring or motor fault). A
 * dead encoder also reads zero at rest, so this cannot catch that one: the encoder check while
 * shooting does (ShooterController).
 */
@Configurable
public final class PreMatchCheck {

    private PreMatchCheck() {
    }

    /** A fresh match battery should rest at least this high, volts. SET BY HAND: a charged 12 V
     *  FTC battery rests near 12.8-13 V; below 12.5 V it is part used. */
    public static double MIN_START_V = 12.5;
    /** At rest the shooter encoders should read under this, rpm. SET BY HAND. */
    public static double REST_RPM = 50.0;

    /** One line per check, each "OK ..." or "!! ...". */
    public static List<String> lines(BioHorsRobot robot) {
        List<String> out = new ArrayList<>();
        out.add(robot.pinpointReady() ? "OK Pinpoint READY" : "!! Pinpoint NOT READY (wait, or check its cable)");
        double v = robot.batteryVolts();
        if (!Double.isFinite(v)) {
            out.add("!! battery: no voltage reading");
        } else {
            out.add(String.format(Locale.ROOT, v >= MIN_START_V ? "OK battery %.1f V" : "!! battery %.1f V (swap it: under %.1f V)",
                    v, MIN_START_V));
        }
        double p = robot.pollenShooter.measuredRpmNow();
        double n = robot.nectarShooter.measuredRpmNow();
        boolean still = Math.abs(p) < REST_RPM && Math.abs(n) < REST_RPM;
        out.add(String.format(Locale.ROOT, still ? "OK shooter encoders at rest" : "!! shooter encoders not at rest: pollen %.0f, nectar %.0f rpm",
                p, n));
        return out;
    }

    /**
     * The V2 robot's lines: the Pinpoint (its status in words), the battery, the one shooter's
     * encoder at rest, and the flower bar's two servos. The hood is optional and not checked.
     */
    public static List<String> lines(BioHorsV2Robot robot) {
        List<String> out = new ArrayList<>();
        out.add((robot.pinpointReady() ? "OK Pinpoint " : "!! Pinpoint ") + robot.pinpointStatusText());
        double v = robot.batteryVolts();
        if (!Double.isFinite(v)) {
            out.add("!! battery: no voltage reading");
        } else {
            out.add(String.format(Locale.ROOT, v >= MIN_START_V ? "OK battery %.1f V" : "!! battery %.1f V (swap it: under %.1f V)",
                    v, MIN_START_V));
        }
        double r = robot.shooter.measuredRpmNow();
        out.add(String.format(Locale.ROOT, Math.abs(r) < REST_RPM ? "OK shooter encoder at rest"
                : "!! shooter encoder not at rest: %.0f rpm", r));
        out.add(robot.flowerBar != null ? "OK flower bar servos" : "!! flower bar: " + robot.flowerBarMissing);
        return out;
    }

    /** True when every line passed. */
    public static boolean allOk(List<String> lines) {
        for (String l : lines) if (!l.startsWith("OK")) return false;
        return true;
    }
}
