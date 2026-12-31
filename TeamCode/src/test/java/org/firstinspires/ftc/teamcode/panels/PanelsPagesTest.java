package org.firstinspires.ftc.teamcode.panels;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.List;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/** Panels shows four short pages and nothing else, and every number on them reaches the robot. */
class PanelsPagesTest {

    private static final Class<?>[] PAGES = {Shooter.class, Shots.class, Switches.class, TurretHoodFlower.class};

    @Test
    void onlyTheFourPagesAreInPanels() throws IOException {
        Path src = Paths.get("src/main/java");
        if (!Files.isDirectory(src)) src = Paths.get("TeamCode/src/main/java");
        try (Stream<Path> files = Files.walk(src)) {
            List<String> marked = files.filter(p -> p.toString().endsWith(".java")).filter(p -> {
                try {
                    return new String(Files.readAllBytes(p), StandardCharsets.UTF_8).contains("\n@Configurable");
                } catch (IOException e) {
                    throw new RuntimeException(e);
                }
            }).map(p -> p.getFileName().toString()).sorted().collect(Collectors.toList());
            assertEquals("[Shooter.java, Shots.java, Switches.java, TurretHoodFlower.java]", marked.toString(),
                    "each @Configurable class is one more drop-down in Panels: add a field to a page instead");
        }
    }

    /** Panels skips final and private fields and nests anything that is not a plain value. */
    @Test
    void everyPageIsShortFlatAndInOrder() {
        for (Class<?> page : PAGES) {
            assertNotNull(page.getAnnotation(Configurable.class), page + " is not in Panels");
            Field[] fields = page.getDeclaredFields();
            boolean[] seen = new boolean[fields.length + 1];
            assertTrue(fields.length <= 10, page + " is too long to read at a glance");
            for (Field f : fields) {
                int m = f.getModifiers();
                assertTrue(Modifier.isPublic(m) && Modifier.isStatic(m) && !Modifier.isFinal(m), f + " is hidden from Panels");
                assertTrue(f.getType() == double.class || f.getType() == boolean.class, f + " is not a plain value");
                int place = f.getAnnotation(Sorter.class).sort();
                assertTrue(place >= 1 && place <= fields.length && !seen[place], f + " has a wrong or repeated place");
                seen[place] = true;
            }
        }
    }

    /** Each field on each page moves exactly one of the robot's numbers, and moves it back. */
    @Test
    void everyFieldReachesTheRobot() throws Exception {
        PanelsPages.sync();
        assertEquals(List.of(), PanelsPages.changes(), "untouched, nothing is changed");
        for (Class<?> page : PAGES) {
            for (Field f : page.getDeclaredFields()) {
                Object was = f.get(null);
                f.set(null, was instanceof Boolean ? (Object) !((Boolean) was) : (Object) ((Double) was + 0.125));
                PanelsPages.sync();
                assertEquals(1, PanelsPages.changes().size(), f.getName() + ": " + PanelsPages.changes());
                f.set(null, was);
                PanelsPages.sync();
                assertEquals(List.of(), PanelsPages.changes(), f.getName() + " goes back");
            }
        }
    }

    /** The names are the robot's: checked by hand for the ones that matter most. */
    @Test
    void theShooterPageMovesTheRightNumbers() {
        double kP = Shooter.kP, rpm = Shooter.targetRpm;
        boolean two = Shooter.twoMotors, reversed = Shooter.shooter2Reversed;
        try {
            Shooter.kP = 0.0123;
            Shooter.targetRpm = 2987;
            Shooter.twoMotors = true;
            Shooter.shooter2Reversed = false;
            PanelsPages.sync();
            assertEquals(0.0123, MechanismConstants.V2_SHOOTER.kP, 0.0);
            assertEquals(2987, MechanismConstants.V2_SHOOTER.targetRpm, 0.0);
            assertTrue(V2Constants.SHOOTER_TWO_MOTORS);
            assertEquals(DcMotorSimple.Direction.FORWARD, V2Constants.SHOOTER_2_DIRECTION);
            assertTrue(PanelsPages.changes().contains("V2_SHOOTER.kP: 0.003 -> 0.0123"), PanelsPages.changes().toString());
        } finally {
            Shooter.kP = kP;
            Shooter.targetRpm = rpm;
            Shooter.twoMotors = two;
            Shooter.shooter2Reversed = reversed;
            PanelsPages.sync();
        }
    }

    /** The automatic tuner writes the robot's numbers: the page follows instead of undoing them. */
    @Test
    void aChangeMadeByTheCodeReachesThePage() {
        PanelsPages.sync();
        double was = MechanismConstants.V2_SHOOTER.kD;
        try {
            MechanismConstants.V2_SHOOTER.kD = 0.0007;
            PanelsPages.sync();
            PanelsPages.sync();
            assertEquals(0.0007, Shooter.kD, 0.0);
            assertEquals(0.0007, MechanismConstants.V2_SHOOTER.kD, 0.0, "the page did not put the old one back");
        } finally {
            MechanismConstants.V2_SHOOTER.kD = was;
            PanelsPages.sync();
        }
    }
}
