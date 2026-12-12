package org.firstinspires.ftc.teamcode.utilities;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.LogDataReceiver;
import java.nio.file.Path;
import java.lang.reflect.Field;
import java.util.List;
import java.util.concurrent.*;
import java.util.concurrent.atomic.AtomicBoolean;
import static org.junit.jupiter.api.Assertions.*;

class RlogTelemetryTest {
    @TempDir Path dir;

    @Test void failedLoggingCannotBlockControlsBehindAStuckReceiver() throws Exception {
        checkStalledReceiver(false);
    }

    @Test void aFullLogQueueDisablesLoggingInsteadOfFloodingTheLoop() throws Exception {
        checkStalledReceiver(true);
    }

    private void checkStalledReceiver(boolean saturate) throws Exception {
        String savedDir=RlogTelemetry.DIR, savedFile=RlogTelemetry.FILE_NAME;
        boolean savedLive=RlogTelemetry.LIVE_SERVER, savedEnabled=RlogTelemetry.ENABLED;
        CountDownLatch entered=new CountDownLatch(1), release=new CountDownLatch(1);
        ExecutorService caller=Executors.newSingleThreadExecutor();
        try {
            RlogTelemetry.ENABLED=true; RlogTelemetry.LIVE_SERVER=false;
            RlogTelemetry.DIR=dir.toString(); RlogTelemetry.FILE_NAME="blocked.rlog";
            AtomicBoolean failClock=new AtomicBoolean();
            assertTrue(RlogTelemetry.start("Blocked", () -> {
                if(failClock.get()) throw new IllegalStateException("clock fault");
                return 0;
            }));
            Field console=Logger.class.getDeclaredField("enableConsole"); console.setAccessible(true);
            assertFalse(console.getBoolean(null), "growing console-copy path disabled");
            Field thread=Logger.class.getDeclaredField("receiverThread");thread.setAccessible(true);
            Object receiver=thread.get(null);
            Field receivers=receiver.getClass().getDeclaredField("dataReceivers");receivers.setAccessible(true);
            @SuppressWarnings("unchecked") List<LogDataReceiver> list=(List<LogDataReceiver>)receivers.get(receiver);
            list.add(table -> {
                entered.countDown();
                boolean interrupted=false;
                while(release.getCount()>0) {
                    try { release.await(); } catch(InterruptedException e) { interrupted=true; }
                }
                if(interrupted) Thread.currentThread().interrupt();
            });
            RlogTelemetry.beginLoop(); RlogTelemetry.record("probe",1.0); RlogTelemetry.endLoop();
            assertTrue(entered.await(2,TimeUnit.SECONDS), "receiver reached the stalled output");
            if (saturate) {
                caller.submit(() -> {
                    for (int i=0; i<1000 && RlogTelemetry.isRunning(); i++) {
                        RlogTelemetry.beginLoop(); RlogTelemetry.record("probe", i); RlogTelemetry.endLoop();
                    }
                }).get(2, TimeUnit.SECONDS);
            } else {
                failClock.set(true);
                caller.submit(RlogTelemetry::beginLoop).get(1,TimeUnit.SECONDS);
            }
            assertFalse(RlogTelemetry.isRunning(), "failure disables logging immediately");
            assertTrue(RlogTelemetry.isCleanupPending(), "stalled receiver is isolated off the control thread");
            assertFalse(caller.submit(() -> RlogTelemetry.start("Next", () -> 0)).get(1,TimeUnit.SECONDS),
                    "skip logging instead of waiting indefinitely or racing the old receiver");
        } finally {
            release.countDown(); caller.shutdownNow(); caller.awaitTermination(2, TimeUnit.SECONDS); RlogTelemetry.stop();
            long deadline=System.nanoTime()+TimeUnit.SECONDS.toNanos(3);
            while(RlogTelemetry.isCleanupPending() && System.nanoTime()<deadline) Thread.sleep(5);
            assertFalse(RlogTelemetry.isCleanupPending(), "cleanup finishes once output unblocks");
            RlogTelemetry.DIR=savedDir; RlogTelemetry.FILE_NAME=savedFile;
            RlogTelemetry.LIVE_SERVER=savedLive; RlogTelemetry.ENABLED=savedEnabled;
        }
    }
}
