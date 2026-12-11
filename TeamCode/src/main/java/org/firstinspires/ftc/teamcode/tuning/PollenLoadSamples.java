package org.firstinspires.ftc.teamcode.tuning;

import java.util.Locale;

/** Labelled bench measurements, not a ball-count model. All speeds are encoder ticks/s. */
public final class PollenLoadSamples {
    private int n;
    private final double[] sum = new double[5];
    private final double[] min = {Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY,
            Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY};
    private final double[] max = {Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY,
            Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY};

    /** Reject unavailable sensors instead of quietly fitting invalid data. */
    public boolean add(double volts, double intakeAmps, double transferAmps,
                       double intakeTicksPerS, double transferTicksPerS) {
        double[] v = {volts, intakeAmps, transferAmps, intakeTicksPerS, transferTicksPerS};
        for (double x : v) if (!Double.isFinite(x)) return false;
        if (volts <= 0 || intakeAmps < 0 || transferAmps < 0) return false;
        n++;
        for (int i = 0; i < v.length; i++) {
            sum[i] += v[i]; min[i] = Math.min(min[i], v[i]); max[i] = Math.max(max[i], v[i]);
        }
        return true;
    }
    public int count() { return n; }
    public double mean(int channel) { return n == 0 ? Double.NaN : sum[channel] / n; }
    public String summary() {
        return String.format(Locale.ROOT,
                "n=%d V=%.2f I=%.2fA T=%.2fA I=%.0ft/s T=%.0ft/s", n,
                mean(0), mean(1), mean(2), mean(3), mean(4));
    }
    public String ranges() {
        return String.format(Locale.ROOT, "I %.2f..%.2fA / %.0f..%.0ft/s; T %.2f..%.2fA / %.0f..%.0ft/s",
                min[1], max[1], min[3], max[3], min[2], max[2], min[4], max[4]);
    }
}
