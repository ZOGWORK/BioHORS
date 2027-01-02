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

    /** A second picture: the fit run and the side panel scrolled to the bottom. */
    static void extraScreenshots(ShotLab lab, ShotLabWindow window, String shot) throws Exception {
        lab.command("fit");
        for (int i = 0; i < 1200 && !lab.idle(); i++) Thread.sleep(100);
        window.scrollSide(1);
        Thread.sleep(500);
        window.saveScreenshot(shot.replace(".png", "-panel.png"));
        // Two spots, in memory only (nothing is saved), to see them drawn; the last one picked.
        lab.dragRobot(-50, -56);
        lab.command("addSpot");
        lab.dragRobot(-34, -58);
        lab.command("addSpot");
        lab.dragEnded();
        for (int i = 0; i < 1200 && !lab.idle(); i++) Thread.sleep(100);
        window.scrollSide(0.75);
        Thread.sleep(500);
        window.saveScreenshot(shot.replace(".png", "-spots.png"));
        window.scrollSide(0);
    }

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
                extraScreenshots(lab, window, shot);
                window.close();
                return;
            }
            while (!window.isClosed()) Thread.sleep(200);
        } finally {
            lab.shutdown();
        }
    }
}
