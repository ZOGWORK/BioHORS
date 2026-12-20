package org.firstinspires.ftc.teamcode.utilities;

/**
 * A boolean's edges, loop to loop: a button press, a fault latching, a state turning on. Each call
 * compares with the value from the call before and then remembers the new one, so call exactly one
 * of {@link #rose}, {@link #fell} or {@link #changed} once a loop for each signal.
 *
 * Start it at the signal's value when you begin watching: a button already held at PLAY is then not
 * a press.
 */
public final class Edge {
    private boolean last;

    public Edge(boolean initial) {
        last = initial;
    }

    /** True when {@code now} is true and was false at the last call. */
    public boolean rose(boolean now) {
        boolean rose = now && !last;
        last = now;
        return rose;
    }

    /** True when {@code now} is false and was true at the last call. */
    public boolean fell(boolean now) {
        boolean fell = !now && last;
        last = now;
        return fell;
    }

    /** True when {@code now} differs from the last call's value. */
    public boolean changed(boolean now) {
        boolean changed = now != last;
        last = now;
        return changed;
    }

    /** The value from the last call (or the start value). */
    public boolean last() {
        return last;
    }
}
