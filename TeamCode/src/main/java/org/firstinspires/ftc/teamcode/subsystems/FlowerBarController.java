package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;

import java.util.function.DoubleSupplier;

/**
 * The flower bar: the low bar at the front that drops into a flower's retrieval opening so the
 * intake can pull pollen out of it. Two servos drive it, mounted facing away from each other, so
 * one is set to REVERSE: the same position then turns both the same way and the bar stays level.
 *
 * Positions (the left servo's number; the right one gets 1 - it, MechanismConstants):
 * <ul>
 *   <li>START: where both sit at init, until the first command (V1: FLOWER_BAR_START; V2: its
 *       own STOWED, V2Constants.FLOWER_BAR_STOWED).</li>
 *   <li>STOWED: the bar up. The robot is at its shortest.</li>
 *   <li>DOWN: out and low, for collecting from a flower. The robot is at its longest.</li>
 *   <li>SHOOTING: raised slightly from DOWN while launching, so the shots clear it.</li>
 * </ul>
 * Toggling moves between STOWED and DOWN. Shooting is an override on top: while it is set the bar
 * sits at SHOOTING, and when it is cleared the bar goes back to where it was.
 */
public class FlowerBarController {

    public enum Position { STOWED, DOWN, SHOOTING }

    private final Servo left;
    private final Servo right;
    /** Null: every move is sent whole (V1). */
    private final ProfiledServo profiled;
    // Read at each command and every update(), so a live edit (Panels) takes effect within a loop.
    private final DoubleSupplier stowedPos;
    private final DoubleSupplier downPos;
    private final DoubleSupplier shootingPos;

    private boolean down;
    private boolean shooting;
    /** False until the first command: until then the bar holds its start position. */
    private boolean commanded;
    private double applied = Double.NaN;

    public FlowerBarController(Servo left, Servo right, double stowedPos, double downPos, double shootingPos) {
        this(left, right, () -> stowedPos, () -> downPos, () -> shootingPos);
    }

    /** With positions read at each command (live-tunable constants); starts at V1's START. */
    public FlowerBarController(Servo left, Servo right, DoubleSupplier stowedPos, DoubleSupplier downPos,
                               DoubleSupplier shootingPos) {
        this(left, right, MechanismConstants.FLOWER_BAR_START, stowedPos, downPos, shootingPos);
    }

    /** As above, starting at {@code startPos} (the V2 robot starts at its own stowed position). */
    public FlowerBarController(Servo left, Servo right, double startPos, DoubleSupplier stowedPos,
                               DoubleSupplier downPos, DoubleSupplier shootingPos) {
        this(left, right, null, startPos, stowedPos, downPos, shootingPos);
    }

    /** The V2 bar: at V2Constants' live positions, along a motion profile. Needs {@link #update()} every loop. */
    public static FlowerBarController v2(Servo left, Servo right) {
        return new FlowerBarController(left, right,
                new ProfiledServo(() -> V2Constants.FLOWER_BAR_MAX_SPEED, () -> V2Constants.FLOWER_BAR_MAX_ACCEL, left, right),
                V2Constants.FLOWER_BAR_STOWED, () -> V2Constants.FLOWER_BAR_STOWED,
                () -> V2Constants.FLOWER_BAR_DOWN, () -> V2Constants.FLOWER_BAR_SHOOTING);
    }

    private FlowerBarController(Servo left, Servo right, ProfiledServo profiled, double startPos, DoubleSupplier stowedPos,
                                DoubleSupplier downPos, DoubleSupplier shootingPos) {
        this.profiled = profiled;
        this.left = left;
        this.right = right;
        this.stowedPos = stowedPos;
        this.downPos = downPos;
        this.shootingPos = shootingPos;
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.REVERSE);  // mirrored mount
        moveTo(startPos);
    }

    public void setDown(boolean down) {
        this.down = down;
        apply();
    }

    public void toggle() {
        setDown(!down);
    }

    /** While true the bar sits at SHOOTING; false puts it back where it was. */
    public void setShooting(boolean shooting) {
        if (this.shooting == shooting) return;
        this.shooting = shooting;
        apply();
    }

    public boolean isDown() {
        return down;
    }

    public Position position() {
        return shooting ? Position.SHOOTING : down ? Position.DOWN : Position.STOWED;
    }

    /**
     * Once a loop: the next step of a profiled move. It also re-reads the current position's number and moves the bar if it changed, so a
     * Panels edit of STOWED / DOWN / SHOOTING moves the bar at once, not at the next command.
     * Nothing before the first command (the bar holds its start position).
     */
    public void update() {
        if (profiled != null) profiled.update();
        if (!commanded) return;
        double p = (shooting ? shootingPos : down ? downPos : stowedPos).getAsDouble();
        if (p != applied) apply();
    }

    private void apply() {
        double p = (shooting ? shootingPos : down ? downPos : stowedPos).getAsDouble();
        commanded = true;
        applied = p;
        moveTo(p);
    }

    private void moveTo(double p) {
        if (profiled != null) {
            profiled.setPosition(p);
        } else {
            left.setPosition(p);
            right.setPosition(p);
        }
    }

    /** Send it the whole way now (the OpMode is ending). */
    public void finishMove() {
        if (profiled != null) profiled.finishMove();
    }
}
