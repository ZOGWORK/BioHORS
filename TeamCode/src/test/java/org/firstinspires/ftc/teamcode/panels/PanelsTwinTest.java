package org.firstinspires.ftc.teamcode.panels;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;

/** The robot's two copies of the pages (Sloth's and the app's), made here with a second class loader. */
class PanelsTwinTest {

    /** Loads its own copy of the team's classes, everything else from the test's loader. */
    private static final class SecondCopy extends ClassLoader {
        SecondCopy() {
            super(PanelsTwinTest.class.getClassLoader());
        }

        @Override protected Class<?> loadClass(String name, boolean resolve) throws ClassNotFoundException {
            if (!name.startsWith("org.firstinspires.ftc.teamcode.")) return super.loadClass(name, resolve);
            synchronized (this) {
                Class<?> c = findLoadedClass(name);
                if (c != null) return c;
                try (InputStream in = getResourceAsStream(name.replace('.', '/') + ".class")) {
                    if (in == null) throw new ClassNotFoundException(name);
                    ByteArrayOutputStream out = new ByteArrayOutputStream();
                    byte[] buffer = new byte[8192];
                    for (int n; (n = in.read(buffer)) > 0; ) out.write(buffer, 0, n);
                    return defineClass(name, out.toByteArray(), 0, out.size());
                } catch (IOException e) {
                    throw new ClassNotFoundException(name, e);
                }
            }
        }
    }

    private double idleRpm;
    private boolean twoMotors;
    private Class<?> shots, shooter;
    private PanelsTwin twin;

    @BeforeEach
    void setUp() throws Exception {
        idleRpm = Shots.idleRpm;
        twoMotors = Shooter.twoMotors;
        ClassLoader app = new SecondCopy();
        shots = Class.forName(Shots.class.getName(), true, app);
        shooter = Class.forName(Shooter.class.getName(), true, app);
        assertNotSame(Shots.class, shots, "two copies, as on the robot");
        twin = new PanelsTwin(app, Shooter.class, Shots.class);
    }

    @AfterEach
    void putBack() {
        Shots.idleRpm = idleRpm;
        Shooter.twoMotors = twoMotors;
        PanelsPages.sync();
    }

    @Test
    void aNumberTypedIntoPanelsReachesTheRobotsCopy() throws Exception {
        shots.getField("idleRpm").setDouble(null, 520);
        shooter.getField("twoMotors").setBoolean(null, !twoMotors);
        twin.read();
        assertEquals(520, Shots.idleRpm, 0.0);
        assertEquals(!twoMotors, Shooter.twoMotors);
    }

    @Test
    void aNumberTheRobotChangedShowsInPanelsAndStays() throws Exception {
        Shots.idleRpm = 610;
        twin.write();
        assertEquals(610, shots.getField("idleRpm").getDouble(null), 0.0);
        twin.read();
        assertEquals(610, Shots.idleRpm, 0.0, "Panels' old number does not come back");
    }

    /** Typed before the first OpMode was run: it still counts. */
    @Test
    void aNumberTypedBeforeTheRobotLookedIsKept() throws Exception {
        ClassLoader app = new SecondCopy();
        Class.forName(Shots.class.getName(), true, app).getField("idleRpm").setDouble(null, 540);
        new PanelsTwin(app, Shots.class).read();
        assertEquals(540, Shots.idleRpm, 0.0);
    }
}
