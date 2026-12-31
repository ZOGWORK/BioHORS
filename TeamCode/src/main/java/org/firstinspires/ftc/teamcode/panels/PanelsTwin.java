package org.firstinspires.ftc.teamcode.panels;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.List;

/**
 * On the robot there are two copies of the pages. Sloth (it comes with Pedro's tuning library) loads the
 * team's code with its own class loader and the OpModes run on that copy; Panels finds the pages by name
 * with the app's loader and shows and edits the other one. So a number typed into Panels never reached the
 * robot (the team, 2026-12-31: idleRpm 520 on the page, 500 on the robot). This keeps the two the same.
 */
final class PanelsTwin {

    private static final class Pair {
        final Field ours, panels;
        Object last;

        Pair(Field ours, Field panels) throws IllegalAccessException {
            this.ours = ours;
            this.panels = panels;
            this.last = ours.get(null);
        }
    }

    private final List<Pair> pairs = new ArrayList<>();

    /** {@code panelsLoader} is the loader Panels finds the pages with. Where it gives the very same
     *  classes (a JVM test, a robot without Sloth) there is nothing to keep the same. */
    PanelsTwin(ClassLoader panelsLoader, Class<?>... pages) {
        for (Class<?> page : pages) {
            try {
                Class<?> other = Class.forName(page.getName(), true, panelsLoader);
                if (other == page) continue;
                for (Field f : page.getDeclaredFields()) {
                    int m = f.getModifiers();
                    if (f.isSynthetic() || !Modifier.isPublic(m) || !Modifier.isStatic(m) || Modifier.isFinal(m)) continue;
                    pairs.add(new Pair(f, other.getField(f.getName())));
                }
            } catch (ReflectiveOperationException | LinkageError e) {
                // Panels has no such page: nothing there to follow.
            }
        }
    }

    /** What was typed into Panels since the last call, to the pages the robot uses. */
    void read() {
        try {
            for (Pair p : pairs) {
                Object typed = p.panels.get(null);
                if (typed.equals(p.last)) continue;
                p.ours.set(null, typed);
                p.last = typed;
            }
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);   // the fields are public
        }
    }

    /** What the robot changed (the tuner's result), to the page Panels shows. */
    void write() {
        try {
            for (Pair p : pairs) {
                Object now = p.ours.get(null);
                if (now.equals(p.last)) continue;
                p.panels.set(null, now);
                p.last = now;
            }
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);
        }
    }
}
