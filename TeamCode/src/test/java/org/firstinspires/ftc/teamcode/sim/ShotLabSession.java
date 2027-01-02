package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.sim.desktop.ShotLabWindow;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;

/**
 * Opens the Shot Lab (docs/SHOT_LAB.md): `.\gradlew.bat shotLab` on Windows, `./gradlew shotLab` elsewhere. Runs
 * only when the shotLab task asks for it, and blocks until the window is closed. No controller, so no GLFW: it opens
 * on macOS too. -Pscreenshot=path (from the project root) writes a 1280 x 720 picture once every answer is in, and
 * closes.
 */
@EnabledIfSystemProperty(named = "sim.shotlab", matches = "true")
class ShotLabSession {

    @Test
    void open() throws Exception {
        ShotLab lab = new ShotLab();
        ShotLabWindow window = ShotLabWindow.open("BioHORS Shot Lab", lab);
        lab.start();
        String shot = System.getProperty("sim.shotlab.screenshot");
        try {
            if (shot != null) {
                window.setSize(1280, 720);
                for (int i = 0; i < 1200 && !lab.idle(); i++) Thread.sleep(100);   // the window's own wait, not sim time
                // One drag and let go, as a student would, now that the JVM is warm: the status shows its time.
                lab.dragRobot(-36, -54);
                lab.dragEnded();
                for (int i = 0; i < 1200 && !lab.idle(); i++) Thread.sleep(100);
                Thread.sleep(500);
                window.saveScreenshot(shot);
                System.out.println("SHOTLAB screenshot " + shot + ": " + lab.view().status);
                window.close();
                return;
            }
            while (!window.isClosed()) Thread.sleep(200);
        } finally {
            lab.shutdown();
        }
    }
}
