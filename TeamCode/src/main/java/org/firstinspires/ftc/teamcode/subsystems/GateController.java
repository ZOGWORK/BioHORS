package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;

import java.util.function.DoubleSupplier;

/**
 * One gate servo, feeding one shooter. The robot has two of these and they
 * are independent: viewed from the top with the intake facing up, the
 * RIGHT gate (gateRight) feeds the pollen shooter and the LEFT gate
 * (gateLeft) feeds the nectar shooter.
 *
 * Open / closed positions are per gate (passed in from MechanismConstants)
 * because the two servos are mounted separately and need not share values.
 * They are read each time the gate is commanded, so a live edit (Panels) takes
 * effect on the next command.
 */
public class GateController {

    private final String label;
    private final Servo servo;
    /** Null: every move is sent whole (V1). */
    private final ProfiledServo profiled;
    private final DoubleSupplier openPos;
    private final DoubleSupplier closedPos;

    private boolean closed = true;

    public GateController(String label, Servo servo, double openPos, double closedPos) {
        this(label, servo, () -> openPos, () -> closedPos);
    }

    /** With positions read at each command (a live-tunable constant). */
    public GateController(String label, Servo servo, DoubleSupplier openPos, DoubleSupplier closedPos) {
        this(label, servo, null, openPos, closedPos);
    }

    /** The V2 gate: at V2Constants' live positions, along a motion profile. Needs {@link #update()} every loop. */
    public static GateController v2(Servo servo) {
        return new GateController("Gate", servo, new ProfiledServo(() -> V2Constants.GATE_MAX_SPEED,
                () -> V2Constants.GATE_MAX_ACCEL, servo), () -> V2Constants.GATE_OPEN, () -> V2Constants.GATE_CLOSED);
    }

    private GateController(String label, Servo servo, ProfiledServo profiled, DoubleSupplier openPos, DoubleSupplier closedPos) {
        this.profiled = profiled;
        this.label = label;
        this.servo = servo;
        this.openPos = openPos;
        this.closedPos = closedPos;
        setClosed(true);
    }

    public String getLabel() {
        return label;
    }

    public void setClosed(boolean closed) {
        this.closed = closed;
        double position = closed ? closedPos.getAsDouble() : openPos.getAsDouble();
        if (profiled != null) profiled.setPosition(position);
        else servo.setPosition(position);
    }

    /** Every loop: the next step of a profiled move. */
    public void update() {
        if (profiled != null) profiled.update();
    }

    /** Send it the whole way now (the OpMode is ending). */
    public void finishMove() {
        if (profiled != null) profiled.finishMove();
    }

    public void toggle() {
        setClosed(!closed);
    }

    public boolean isClosed() {
        return closed;
    }
}
