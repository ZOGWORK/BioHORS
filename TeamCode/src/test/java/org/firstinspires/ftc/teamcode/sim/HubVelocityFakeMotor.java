package org.firstinspires.ftc.teamcode.sim;

import org.horizon36596.simloop.fakehardware.FakeMotor;

/**
 * A FakeMotor whose getVelocity() reads like a REV hub's: whole encoder counts over a fixed window,
 * so it moves in steps of 1 / window ticks/s and dithers between neighbouring steps. With a 28-tick
 * encoder and a 50 ms window that is 20 ticks/s, about 43 rpm a step.
 *
 * VELOCITY_WINDOW_S: APPROX, from the robot's own log (V2TeleOp-20261212-152147.rlog): at low
 * speed Shooter/measuredRpm sits on multiples of about 43 rpm (0, 43, 86, 129, 171), i.e. 20
 * ticks/s steps, i.e. counts over 50 ms. A window of 0 (the default) reads the exact velocity.
 */
public class HubVelocityFakeMotor extends FakeMotor {
    public static final double HUB_VELOCITY_WINDOW_S = 0.05;

    private double windowS = 0.0;
    private double timeS = 0.0;
    // (time, physical position) per update, newest last; enough for a 0.25 s look-back at 50 Hz.
    private final double[] histT = new double[64];
    private final double[] histPos = new double[64];
    private int histN = 0;

    public HubVelocityFakeMotor(double maxTicksPerSecond, double responsePerSecond, double ticksPerRev) {
        super(maxTicksPerSecond, responsePerSecond, ticksPerRev);
        push();
    }

    private double readJitterS = 0.0;
    private java.util.Random jitterRandom = new java.util.Random(1);

    /**
     * A position read that lands up to {@code jitterS} before the moment the code thinks it read
     * (uniform, seeded), as a USB read on the real hub does. 0 (the default) = exact. APPROX from
     * the robot (V2ShooterTuner-20261212-175040.rlog): at a steady 3100 rpm (the hub's own velocity
     * 3086..3171) the tuner's position-over-0.1 s speed swung 2964..3262, about +-7 ticks, i.e.
     * reads about 5 ms off: up to 10 ms.
     */
    public void setPositionReadJitterS(double jitterS, long seed) {
        this.readJitterS = jitterS;
        this.jitterRandom = new java.util.Random(seed);
    }

    @Override
    public int getCurrentPosition() {
        int exact = super.getCurrentPosition();
        if (!(readJitterS > 0)) return exact;
        double back = positionAt(timeS) - positionAt(timeS - jitterRandom.nextDouble() * readJitterS);
        double exactV = super.getVelocity();
        double physical = getPhysicalVelocityTicksPerSecond();
        double dirSign = (physical == 0.0 || exactV == 0.0) ? 1.0 : Math.signum(exactV) * Math.signum(physical);
        return exact - (int) Math.round(dirSign * back);
    }

    /** 0 = the exact velocity, as a plain FakeMotor reads. */
    public void setVelocityWindowS(double windowS) {
        this.windowS = windowS;
    }

    @Override
    public void update(double dt) {
        super.update(dt);
        timeS += dt;
        push();
    }

    private void push() {
        if (histN == histT.length) {
            System.arraycopy(histT, 1, histT, 0, histN - 1);
            System.arraycopy(histPos, 1, histPos, 0, histN - 1);
            histN--;
        }
        histT[histN] = timeS;
        histPos[histN] = getPhysicalPositionTicks();
        histN++;
    }

    /** Physical position at time t, linear between updates (clamped to the history). */
    private double positionAt(double t) {
        if (t <= histT[0]) return histPos[0];
        for (int i = histN - 1; i > 0; i--) {
            if (histT[i - 1] <= t) {
                double f = (t - histT[i - 1]) / Math.max(1e-12, histT[i] - histT[i - 1]);
                return histPos[i - 1] + f * (histPos[i] - histPos[i - 1]);
            }
        }
        return histPos[0];
    }

    @Override
    public double getVelocity() {
        if (!(windowS > 0)) return super.getVelocity();
        // Whole counts now and one window ago, like the hub's own sampling.
        double counts = Math.floor(positionAt(timeS)) - Math.floor(positionAt(timeS - windowS));
        // In the direction FakeMotor itself reports (its direction setting).
        double exact = super.getVelocity();
        double physical = getPhysicalVelocityTicksPerSecond();
        double dirSign = (physical == 0.0 || exact == 0.0) ? 1.0 : Math.signum(exact) * Math.signum(physical);
        return dirSign * counts / windowS;
    }
}
