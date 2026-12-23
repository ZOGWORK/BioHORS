package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.subsystems.V2Constants;
import org.firstinspires.ftc.teamcode.vision.HiveSighting;
import org.horizon36596.simloop.vision.AprilTagLayout;
import org.horizon36596.simloop.vision.CameraLens;
import org.horizon36596.simloop.vision.CameraMount;
import org.horizon36596.simloop.vision.SimTagCamera;
import org.horizon36596.simloop.vision.TagSighting;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.function.DoubleUnaryOperator;
import java.util.function.Supplier;

/**
 * The hive camera on the V2 sim's turret: which hive tags the C270 sees and where, from SimLoop's own
 * camera and tag geometry. It works out nothing with HiveVision's maths, so a mistake there cannot
 * hide in here too. Frames come at 10 Hz and arrive 0.1 s late: both PLACEHOLDER (not measured).
 *
 * A sighting is plain numbers (it crosses into the teleop's class loader):
 * {alliance, cell, tags, x, y, z, 9 rotation numbers row by row, age s}.
 */
public final class HiveCameraSim implements Supplier<List<double[]>> {

    static final double FRAME_S = 0.1, DELAY_S = 0.1;   // PLACEHOLDER
    static final double RED = 0, BLUE = 1, NORTH = 0, SOUTH = 1;

    /** SPEC: the SDK's C270 calibration at 640x480 (its distortion left out, as the SDK's solve does). */
    private static final CameraLens C270 = new CameraLens(822.317, 822.317, 319.495, 242.502, 640, 480);
    private static final double MAX_RANGE_IN = 120.0, MAX_INCIDENCE_DEG = 70.0;   // PLACEHOLDER

    // The hive, written out here on purpose and not read from HiveVision. SPEC (manual TU14, the SDK).
    private static final double[] PIVOT_X = {-12.75, 12.75};
    private static final double PIVOT_Z = 43.95;
    private static final double TAG_ALONG = 21.455 - 7.1874;   // tag centres from the pivot along the bar
    private static final double TAG_FLOOR = -1.4;              // APPROX: the cell floor under the pivot line
    private static final double[] TAG_ACROSS = {-6.5, -2.75, 2.75, 6.5};   // from the cluster's middle, reader's right +
    private static final double TAG_SIZE = 3.25;

    private final BioHorsV2Sim robot;
    private final double dt;
    private double nowS;
    private double nextFrameS;
    private final ArrayDeque<List<double[]>> inFlight = new ArrayDeque<>();
    private final ArrayDeque<Double> takenAtS = new ArrayDeque<>();
    private final Random random = new Random(270);

    /** Each hive's tilt at a time, degrees, + = north cell up. Starts as a match does: RED's south
     *  cell up, BLUE's north. */
    DoubleUnaryOperator redTiltDeg = t -> -30.0, blueTiltDeg = t -> 30.0;
    /** The turret really points this far left of where its servos say (gears meshed off), degrees. */
    double meshErrorDeg;
    /** Random error on each sighting: angle, degrees, and distance, a fraction (one sigma). */
    double noiseDeg, noiseFraction;
    boolean blind;
    /** How often the teleop asked for frames. */
    int asked;

    HiveCameraSim(BioHorsV2Sim robot, double dt) {
        this.robot = robot;
        this.dt = dt;
    }

    /** Before each teleop loop. */
    void tick() {
        nowS += dt;
        if (nowS < nextFrameS - 1e-9) return;
        nextFrameS = nowS + FRAME_S;
        inFlight.add(blind ? Collections.emptyList() : observe(pivotX(), pivotY(), turretDirRad(),
                redTiltDeg.applyAsDouble(nowS), blueTiltDeg.applyAsDouble(nowS)));
        takenAtS.add(nowS);
    }

    double turretDirRad() {
        return robot.drivePlant.getHeading() + Math.toRadians(robot.turretDeg() + meshErrorDeg);
    }

    double pivotX() {
        return robot.drivePlant.getX() + V2Constants.TURRET_X_OFFSET_IN * Math.cos(robot.drivePlant.getHeading());
    }

    double pivotY() {
        return robot.drivePlant.getY() + V2Constants.TURRET_X_OFFSET_IN * Math.sin(robot.drivePlant.getHeading());
    }

    @Override
    public List<double[]> get() {
        asked++;
        List<double[]> out = new ArrayList<>();
        while (!takenAtS.isEmpty() && nowS - takenAtS.peek() >= DELAY_S - 1e-9) {
            double age = nowS - takenAtS.remove();
            for (double[] s : inFlight.remove()) {
                s[15] = age;
                addNoise(s);
                out.add(s);
            }
        }
        return out;
    }

    private void addNoise(double[] s) {
        if (noiseDeg == 0.0 && noiseFraction == 0.0) return;
        double scale = 1.0 + noiseFraction * random.nextGaussian();
        for (int i = 3; i < 6; i++) s[i] *= scale;
        // A small turn about each camera axis in turn, of the cluster where it stands.
        for (int axis = 0; axis < 3; axis++) {
            double a = Math.toRadians(noiseDeg * random.nextGaussian()), c = Math.cos(a), n = Math.sin(a);
            int p = 6 + 3 * ((axis + 1) % 3), q = 6 + 3 * ((axis + 2) % 3);
            for (int col = 0; col < 3; col++) {
                double u = s[p + col], v = s[q + col];
                s[p + col] = c * u - n * v;
                s[q + col] = n * u + c * v;
            }
        }
    }

    /** What the camera sees with the turret's pivot at a field point and the turret facing a field
     *  direction; ages 0. */
    static List<double[]> observe(double pivotX, double pivotY, double turretDirRad, double redTiltDeg, double blueTiltDeg) {
        SimTagCamera camera = new SimTagCamera(C270, new CameraMount(V2Constants.HIVE_CAMERA_FORWARD_IN,
                V2Constants.HIVE_CAMERA_LEFT_IN, V2Constants.HIVE_CAMERA_UP_IN,
                Math.toRadians(V2Constants.HIVE_CAMERA_YAW_DEG),
                -Math.toRadians(V2Constants.HIVE_CAMERA_PITCH_UP_DEG)),   // SimLoop's pitch is + down
                1.0, MAX_RANGE_IN, MAX_INCIDENCE_DEG, Collections.emptyList());
        AprilTagLayout.Builder layout = AprilTagLayout.builder();
        int[][] firstId = {{30, 34}, {42, 38}};   // SPEC: [RED, BLUE][north, south]
        for (int a = 0; a < 2; a++) {
            double tilt = Math.toRadians(a == 0 ? redTiltDeg : blueTiltDeg);
            for (int cell = 0; cell < 2; cell++) {
                double end = cell == 0 ? 1.0 : -1.0;
                // The bar turned by the tilt: a point (along, floor) on it, from the side.
                double y = end * TAG_ALONG * Math.cos(tilt) - TAG_FLOOR * Math.sin(tilt);
                double z = PIVOT_Z + end * TAG_ALONG * Math.sin(tilt) + TAG_FLOOR * Math.cos(tilt);
                // The underside faces the side that is up: north with the north cell up.
                double facing = tilt > 0 ? Math.PI / 2 : -Math.PI / 2;
                double facesUp = -(Math.PI / 2 - Math.abs(tilt));
                for (int i = 0; i < 4; i++) {
                    // The reader's right is field +X at the south cell and -X at the north one.
                    layout.addTiltedTag(firstId[a][cell] + i, PIVOT_X[a] - end * TAG_ACROSS[i], y, z, facing, facesUp, TAG_SIZE);
                }
            }
        }
        List<double[]> out = new ArrayList<>();
        List<TagSighting> tags = camera.observe(layout.build(), pivotX, pivotY, turretDirRad);
        for (int a = 0; a < 2; a++) {
            for (int cell = 0; cell < 2; cell++) {
                boolean cellDown = ((a == 0 ? redTiltDeg : blueTiltDeg) > 0) != (cell == 0);
                double[] s = null;
                for (TagSighting t : tags) {
                    int i = t.getId() - firstId[a][cell];
                    if (i < 0 || i > 3) continue;
                    if (s == null) s = cluster(a, cell, t, TAG_ACROSS[i], cellDown);
                    s[2]++;
                }
                if (s != null) out.add(s);
            }
        }
        return out;
    }

    /** The cluster's pose from one tag's. SimLoop's tag always reads upright; a cell that is down shows
     *  its tags upside down, so those are turned half way round about their own middle. */
    private static double[] cluster(int alliance, int cell, TagSighting t, double across, boolean upsideDown) {
        double[] s = new double[16];
        s[0] = alliance;
        s[1] = cell;
        double turn = upsideDown ? -1.0 : 1.0;
        for (int row = 0; row < 3; row++) {
            for (int col = 0; col < 3; col++) {
                s[6 + 3 * row + col] = (col == 2 ? 1.0 : turn) * t.getCameraToTag().rotation(row, col);
            }
        }
        double[] centre = {t.getCameraToTag().getXInches(), t.getCameraToTag().getYInches(), t.getCameraToTag().getZInches()};
        double[] tagInCluster = {across, 7.1874, -5.622};   // SPEC (the SDK's getBioBuzzCluster)
        for (int row = 0; row < 3; row++) {
            s[3 + row] = centre[row];
            for (int col = 0; col < 3; col++) s[3 + row] -= s[6 + 3 * row + col] * tagInCluster[col];
        }
        return s;
    }

    /** As the robot code's own sightings, for tests that do not run the teleop. */
    static List<HiveSighting> sightings(List<double[]> seen) {
        List<HiveSighting> out = new ArrayList<>();
        for (double[] s : seen) out.add(ConfiguredV2TeleOp.sighting(s));
        return out;
    }
}
