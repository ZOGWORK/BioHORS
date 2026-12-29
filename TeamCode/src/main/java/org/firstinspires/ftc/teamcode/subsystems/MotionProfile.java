package org.firstinspires.ftc.teamcode.subsystems;

/**
 * A trapezoidal motion profile, stepped once a loop: speeds up at a set acceleration, holds a top
 * speed, and slows down in time to stop on the goal. The goal may change at any moment; it carries on
 * from the position and speed it has. Any unit, as long as all the numbers share it. No hardware.
 */
public final class MotionProfile {

    /** PLACEHOLDER: a loop longer than this counts as this long, seconds, so a hiccup is not one big jump. */
    static final double MAX_STEP_S = 0.05;

    private double position, velocity;

    public double position() {
        return position;
    }

    public double velocity() {
        return velocity;
    }

    /** At this position now, at rest. */
    public void jumpTo(double position) {
        this.position = position;
        velocity = 0.0;
    }

    /** The coordinates move by this much under it: same motion, new numbers. */
    void shift(double by) {
        position += by;
    }

    /** One loop toward the goal. */
    public void step(double goal, double dt, double maxSpeed, double maxAccel) {
        dt = Math.min(dt, MAX_STEP_S);
        if (!(dt > 0.0)) return;
        double error = goal - position;
        double change = maxAccel * dt;
        // Close enough to be there after this loop, and slow enough to stop dead in the next one.
        double landing = error / dt;
        if (Math.abs(landing) <= change / 2.0 && Math.abs(landing - velocity) <= change) {
            jumpTo(goal);
            return;
        }
        // The fastest speed that, held for this loop, still leaves room to stop on the goal:
        // v dt + v^2 / (2 a) = |error|.
        double wanted = maxAccel * (Math.sqrt(dt * dt + 2.0 * Math.abs(error) / maxAccel) - dt);
        wanted = Math.copySign(Math.min(wanted, maxSpeed), error);
        velocity += Math.max(-change, Math.min(change, wanted - velocity));
        position += velocity * dt;
    }
}
