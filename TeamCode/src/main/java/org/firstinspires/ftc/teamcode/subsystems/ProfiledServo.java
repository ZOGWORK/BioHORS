package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * One servo, or several given the same position, moved along a {@link MotionProfile} instead of being
 * sent straight to the end (the team, 2026-12-29). Positions and speeds are servo units. Call
 * {@link #update()} every loop, or it does not move. V2Constants.SERVO_PROFILES_ENABLED false: every
 * move is sent whole.
 *
 * A servo reports no position, so the first move has nowhere known to start from and is sent whole.
 */
public final class ProfiledServo {

    private final Servo[] servos;
    private final DoubleSupplier maxSpeed, maxAccel;
    private final ElapsedTime sinceStep;
    private final MotionProfile profile = new MotionProfile();
    private double goal = Double.NaN, sent = Double.NaN;

    /** @param maxSpeed servo units per second; @param maxAccel servo units per second, per second */
    public ProfiledServo(DoubleSupplier maxSpeed, DoubleSupplier maxAccel, Servo... servos) {
        this(maxSpeed, maxAccel, ElapsedTime::new, servos);
    }

    /** With a timer factory (tests pass a simulated clock). */
    public ProfiledServo(DoubleSupplier maxSpeed, DoubleSupplier maxAccel, Supplier<ElapsedTime> timers, Servo... servos) {
        this.maxSpeed = maxSpeed;
        this.maxAccel = maxAccel;
        this.servos = servos;
        sinceStep = timers.get();
    }

    /** Go here, along the profile. */
    public void setPosition(double position) {
        boolean first = Double.isNaN(goal);
        // Noise in what it follows (the hood: the distance) must not keep a servo working.
        if (first || !V2Constants.SERVO_PROFILES_ENABLED || Math.abs(position - goal) >= V2Constants.SERVO_QUIET) goal = position;
        if (first) finishMove();
        else update();
    }

    /** Every loop: the next step of the move. */
    public void update() {
        if (Double.isNaN(goal)) return;
        double dt = sinceStep.seconds();
        sinceStep.reset();
        if (V2Constants.SERVO_PROFILES_ENABLED) profile.step(goal, dt, maxSpeed.getAsDouble(), maxAccel.getAsDouble());
        else profile.jumpTo(goal);
        send();
    }

    /** Send the servo the whole way now: for the end of an OpMode, when no more loops will come. */
    public void finishMove() {
        if (Double.isNaN(goal)) return;
        sinceStep.reset();
        profile.jumpTo(goal);
        send();
    }

    private void send() {
        double p = profile.position();
        if (p == sent) return;   // skip a repeat hub write
        sent = p;
        for (Servo s : servos) s.setPosition(p);
    }
}
