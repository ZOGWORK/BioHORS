package org.firstinspires.ftc.teamcode.sim;

import java.util.ArrayList;
import java.util.List;

/**
 * Pollen in V2's transfer, going into the flywheel: what makes a volley's later pollen slow.
 *
 * The pollen sit in a line behind the gate. While the gate is REALLY open and the transfer runs in,
 * the line moves; a pollen reaches the wheel after TRAVEL_S of full-power transfer since the one
 * before (the first after FIRST_TRAVEL_S), and while it is in contact it loads the flywheel, which
 * slows it. The transfer stopped, the line stops. The flywheel's true speed as each pollen reaches
 * the wheel is its launch speed, kept in {@link #launchRpm}.
 *
 * Numbers APPROX from the robot's logs (2026-12-12): a 4-pollen volley at full feed went into the
 * wheel in about 0.25 s, so about 0.06 s apart, and the flywheel fell 300-450 rpm with the motor at
 * full power. LOAD is CALIBRATED FROM SIM to that: the old timed window spreads the 4 by about 356
 * rpm (VolleyGatingSimTest.ungatedTheLastPollenLeavesFarSlower). One pollen alone then dips the sim
 * flywheel about 225 rpm, sharp and short; the robot's "80-100 rpm" for one pollen was read
 * through the hub's 50 ms velocity window, which smooths a short dip, so the two are not compared.
 */
final class VolleyBalls {

    static final double FIRST_TRAVEL_S = 0.03;   // APPROX: the first sits against the gate
    static final double TRAVEL_S = 0.06;         // APPROX: about 0.06 s apart at full feed
    static final double CONTACT_S = 0.06;        // APPROX: a pollen loads the wheel until the next arrives
    /** Load while a pollen is in contact, a fraction of the motor's torque. CALIBRATED FROM SIM
     *  (see the class comment). */
    static double LOAD = 0.40;

    private final BioHorsV2Sim sim;
    private int aboard;
    private double travel = 0.0;
    private double contactLeft = 0.0;
    private boolean first = true;
    final List<Double> launchRpm = new ArrayList<>();
    final List<Double> launchTimeS = new ArrayList<>();
    private double timeS = 0.0;

    VolleyBalls(BioHorsV2Sim sim, int aboard) {
        this.sim = sim;
        this.aboard = aboard;
    }

    int aboard() {
        return aboard;
    }

    /** After sim.step, every tick. */
    void step(double dt) {
        timeS += dt;
        if (contactLeft > 0) {
            contactLeft -= dt;
            if (contactLeft <= 0) sim.shooter.setExternalTorqueFraction(0.0);
        }
        double feed = sim.transfer.getPower();
        if (aboard > 0 && sim.gateReallyOpen() && feed > 0.1) {
            travel += dt * Math.min(1.0, feed);
            double need = first ? FIRST_TRAVEL_S : TRAVEL_S;
            if (travel >= need) {
                travel -= need;
                first = false;
                aboard--;
                launchRpm.add(sim.shooterRpm());
                launchTimeS.add(timeS);
                // Against the wheel's spin, whichever way the motor turns.
                double v = sim.shooter.getPhysicalVelocityTicksPerSecond();
                sim.shooter.setExternalTorqueFraction(-LOAD * Math.signum(v == 0 ? 1.0 : v));
                contactLeft = CONTACT_S;
            }
        }
    }

    /** Fastest minus slowest launch, rpm. */
    double spreadRpm() {
        double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
        for (double r : launchRpm) {
            lo = Math.min(lo, r);
            hi = Math.max(hi, r);
        }
        return hi - lo;
    }
}
