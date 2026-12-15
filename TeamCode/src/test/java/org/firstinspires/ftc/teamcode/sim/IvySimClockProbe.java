package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * A bare OpMode for {@link IvySimTimeTest}: it uses Ivy the way every V2 OpMode does (reset, schedule,
 * execute once a loop) and publishes what it saw on OpMode.blackboard.
 *
 * Before its own Scheduler.reset() it runs Scheduler.execute() once: a command an EARLIER run left in
 * the scheduler would run then and bump {@link #LEFTOVER_TICKS}. Each run leaves one such command (an
 * infinite counter, never cancelled), so a scheduler shared between runs shows up as a nonzero
 * {@link #STALE_TICKS}.
 */
public class IvySimClockProbe extends LinearOpMode {

    static final String FIRED_AT_S = "ivyprobe.firedAtS";
    static final String LEFTOVER_TICKS = "ivyprobe.leftoverTicks";
    static final String STALE_TICKS = "ivyprobe.staleTicks";
    /** The wait inside the scheduled sequence, ms. SET BY HAND: half a second, 25 sim ticks. */
    static final double WAIT_MS = 500.0;

    @Override
    public void runOpMode() {
        int before = leftoverTicks();
        Scheduler.execute();   // only a command left over from an earlier run can tick here
        blackboard.put(STALE_TICKS, leftoverTicks() - before);
        Scheduler.reset();

        waitForStart();
        ElapsedTime sincePlay = new ElapsedTime();
        double[] firedAt = {Double.NaN};
        Scheduler.schedule(Groups.sequential(
                Commands.waitMs(WAIT_MS),
                Commands.instant(() -> firedAt[0] = sincePlay.seconds())));
        // Deliberately left running at the end (no reset in a finally): the next run must not see it.
        Scheduler.schedule(Commands.infinite(() -> blackboard.put(LEFTOVER_TICKS, leftoverTicks() + 1)));
        while (opModeIsActive()) {
            Scheduler.execute();
            blackboard.put(FIRED_AT_S, firedAt[0]);
        }
    }

    private static int leftoverTicks() {
        Object v = blackboard.get(LEFTOVER_TICKS);
        return v instanceof Integer ? (Integer) v : 0;
    }
}
