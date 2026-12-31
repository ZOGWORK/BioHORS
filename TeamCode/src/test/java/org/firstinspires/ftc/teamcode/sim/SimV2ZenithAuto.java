package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.zenith.BioHorsV2ZenithRobot;
import org.horizon36596.simloop.plant.MecanumDrivePlant;
import org.horizon36596.zenith.AutoSource;
import org.horizon36596.zenith.ivy.AutoFromFile;
import org.horizon36596.zenith.ivy.AutoTraceWriter;
import org.horizon36596.zenith.ivy.ZenithRobot;

import java.io.File;
import java.io.IOException;
import java.io.UncheckedIOException;

/**
 * The OpMode `zenith deploy` generates for a V2 auto (zenith/generated/V2OneTipAuto: an Ivy
 * AutoFromFile that builds BioHorsV2ZenithRobot), with only what a sim needs added: the auto's name
 * and folder come from the test through OpMode.blackboard (the sim has no Android assets), every
 * step is wrapped in Zenith's trace recorder (AutoTraceWriter.traced), every loop records the
 * follower's pose (belief) and the plant's (truth), and each loop publishes whether the routine is
 * still running. The trace goes to TRACE_FILE, for `zenith sim` to read.
 */
public final class SimV2ZenithAuto extends AutoFromFile {

    static final String AUTO = "zenith.v2sim.auto";
    static final String SOURCE_DIR = "zenith.v2sim.sourceDir";
    static final String TRACE_FILE = "zenith.v2sim.traceFile";
    static final String TICK_S = "zenith.v2sim.tickS";
    static final String DRIVE_PLANT = "zenith.v2sim.drivePlant";
    /** "RUNNING" while the routine runs, "DONE" once it has finished. */
    static final String ROUTINE = "zenith.v2sim.routine";
    /** Pollen fed by volleys so far (BioHorsV2ZenithRobot.launched). */
    static final String LAUNCHED = "zenith.v2sim.launched";

    private AutoTraceWriter trace;
    private MecanumDrivePlant plant;
    private long startNanos;
    private boolean started;

    @Override
    protected String autoName() {
        return (String) blackboard.get(AUTO);
    }

    @Override
    protected ZenithRobot createRobot() {
        DesignedHood.set();   // each run has its own class loader, so nothing to put back
        return new BioHorsV2ZenithRobot() {
            @Override
            public Command step(String id, Command body) {
                return trace.traced(id, body);
            }
        };
    }

    @Override
    public void initialize() {
        trace = new AutoTraceWriter(autoName(), (Double) blackboard.get(TICK_S));
        plant = (MecanumDrivePlant) blackboard.get(DRIVE_PLANT);
        setAutoSource(AutoSource.directory(new File((String) blackboard.get(SOURCE_DIR))));
        super.initialize();
    }

    /** Trace time 0 is the whistle: the moment the routine is scheduled. */
    @Override
    public void startRoutine() {
        startNanos = nanoTime();
        started = true;
        trace.tick(0);
        super.startRoutine();
        record();
    }

    @Override
    public void run() {
        trace.tick((nanoTime() - startNanos) / 1e9);
        super.run();
        record();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            super.runOpMode();
        } finally {
            try {
                trace.write(new File((String) blackboard.get(TRACE_FILE)));
            } catch (IOException e) {
                throw new UncheckedIOException(e);
            }
        }
    }

    private void record() {
        blackboard.put(ROUTINE, Scheduler.isRunning(routine()) ? "RUNNING" : "DONE");
        blackboard.put(LAUNCHED, ((BioHorsV2ZenithRobot) robot()).launched());
        if (!started) return;
        Pose belief = currentPose();
        trace.pose(belief.x(), belief.y(), belief.heading());
        trace.truthPose(plant.getX(), plant.getY(), plant.getHeading());
    }
}
