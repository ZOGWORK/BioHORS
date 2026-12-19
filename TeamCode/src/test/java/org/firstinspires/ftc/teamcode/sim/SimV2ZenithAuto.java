package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.ivy.Scheduler;

import org.firstinspires.ftc.teamcode.zenith.BioHorsV2ZenithRobot;
import org.horizon36596.zenith.AutoSource;
import org.horizon36596.zenith.ivy.AutoFromFile;
import org.horizon36596.zenith.ivy.ZenithRobot;

import java.io.File;

/**
 * The OpMode `zenith deploy` generates for a V2 auto (zenith/generated/V2OneTipAuto: an Ivy
 * AutoFromFile that builds BioHorsV2ZenithRobot), with only what a sim needs added: the auto's name
 * and folder come from the test through OpMode.blackboard (the sim has no Android assets), and each
 * loop publishes whether the routine is still running.
 */
public final class SimV2ZenithAuto extends AutoFromFile {

    static final String AUTO = "zenith.v2sim.auto";
    static final String SOURCE_DIR = "zenith.v2sim.sourceDir";
    /** "RUNNING" while the routine runs, "DONE" once it has finished. */
    static final String ROUTINE = "zenith.v2sim.routine";
    /** Pollen fed by volleys so far (BioHorsV2ZenithRobot.launched). */
    static final String LAUNCHED = "zenith.v2sim.launched";

    @Override
    protected String autoName() {
        return (String) blackboard.get(AUTO);
    }

    @Override
    protected ZenithRobot createRobot() {
        return new BioHorsV2ZenithRobot();
    }

    @Override
    public void initialize() {
        setAutoSource(AutoSource.directory(new File((String) blackboard.get(SOURCE_DIR))));
        super.initialize();
    }

    @Override
    public void startRoutine() {
        super.startRoutine();
        publish();
    }

    @Override
    public void run() {
        super.run();
        publish();
    }

    private void publish() {
        blackboard.put(ROUTINE, Scheduler.isRunning(routine()) ? "RUNNING" : "DONE");
        blackboard.put(LAUNCHED, ((BioHorsV2ZenithRobot) robot()).launched());
    }
}
