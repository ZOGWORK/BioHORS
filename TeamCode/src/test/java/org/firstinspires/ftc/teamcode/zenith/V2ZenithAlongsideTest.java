package org.firstinspires.ftc.teamcode.zenith;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * V2ZenithCommands.alongside, the `score` verb's combinator. Zenith builds every step of an auto at
 * INIT, so anything `score` reports (the volley the lights follow) must happen when the step STARTS,
 * not when it is built; the step is done the loop its main command is, and the helper (the turret
 * aim) is interrupted then.
 */
class V2ZenithAlongsideTest {

    @Test
    void reportsOnStartNotOnBuildAndEndsWithItsMainCommand() {
        List<String> log = new ArrayList<>();
        boolean[] mainDone = {false};
        Command main = Command.build()
                .setStart(() -> log.add("main start"))
                .setExecute(() -> log.add("main execute"))
                .setDone(() -> mainDone[0])
                .setEnd(c -> log.add("main end " + c));
        Command helper = Command.build()
                .setStart(() -> log.add("helper start"))
                .setExecute(() -> log.add("helper execute"))
                .setDone(() -> false)
                .setEnd(c -> log.add("helper end " + c));

        Command step = V2ZenithCommands.alongside(main, helper, () -> log.add("started"));
        assertTrue(log.isEmpty(), "building the step reports nothing: " + log);

        step.start();
        assertEquals(List.of("started", "main start", "helper start"), log);
        step.execute();
        assertFalse(step.done());
        mainDone[0] = true;
        assertTrue(step.done(), "done the loop its main command is");
        step.end(EndCondition.NATURALLY);
        assertEquals(List.of("started", "main start", "helper start", "main execute", "helper execute",
                "main end NATURALLY", "helper end INTERRUPTED"), log);
    }
}
