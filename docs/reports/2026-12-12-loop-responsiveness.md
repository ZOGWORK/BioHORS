# TeleOp loop and disconnect audit — 2026-12-12

## Evidence and limits

Audited current V2 TeleOp, its hardware construction and controllers, Pinpoint/localizer integration, flower-bar controls, motor/pollen sensing, match logging, stop paths, and dependency callbacks. The computer had no connected ADB devices during this audit. No new robot run, reboot trace, radio trace or physical power test was available. Nothing was installed or actuated.

The saved hardware log `TeamCode/build/sim/transfer-real-20261211.rlog` (copied previously from `V2TeleOp-20261211-010345.rlog`) has 6292 frames across about 112 s. Recorded loop times: median 16.607 ms, p95 26.802 ms, p99 35.574 ms, maximum 70.935 ms. Recorded battery voltage minimum 9.216 V, median 12.402 V. This is historical evidence of voltage sag and some slower loops, not proof of the cause of the latest disconnect. No multi-second stall is recorded in that file; a log can end before recording a crash or power loss.

## Confirmed code findings and changes

| Finding | Evidence | Change |
|---|---|---|
| Logging failure could block control | PsiKit 0.2.0-beta2 `Logger.reset()` calls an unbounded `ReceiverThread.join()`. RlogTelemetry previously called it synchronously from `fail()`, including ACTIVE-loop record/begin/end calls. | Disable logging immediately and clean up on one daemon thread. STOP/start wait at most 100 ms; a new log is skipped if the previous cleanup is still stuck. A permanently blocked receiver disables future logging until restart rather than blocking controls. |
| Console capture can grow over time | Exact dependency bytecode: `ConsoleSourceImpl` retains complete stdout/stderr byte arrays, and `getNewData()` converts the complete arrays to strings each logging cycle before slicing the new tail. | Disable PsiKit console capture before starting the logger. Android logcat still records normal console output. File telemetry remains available. A full receiver queue also disables logging so it cannot repeatedly print overflow errors and clone/drop frames every control cycle. |
| Live streaming competes for resources by default | `LIVE_SERVER` was true. Previously collected Hub logcat also reported an RLOG-server port-5800 bind error; this alone does not establish the disconnect cause. | Live streaming is opt-in (`LIVE_SERVER=false`); file RLOG stays on. |
| V2 bypassed its own voltage cache | ShooterController read the VoltageSensor each cycle, while robot.batteryVolts already throttled reads to 0.25 s. V1 already wired this cache correctly. | V2 shooter uses the same cached source as telemetry. |
| Intake current was a separate transaction every intake loop | `IntakeCurrentSensor.update()` requested motor current on each control cycle. Current is outside bulk encoder reads. | Sample at most every 0.05 s, keeping inward-only/settle/debounce guards. Convert the existing filter alpha from its nominal 50 Hz reference to elapsed sample time. |
| Exceptions could skip team cleanup | TeleOp and auto called stop/log-close only after their normal loop exits. A mechanism exception bypassed them. | `finally` stops mechanisms before bounded logging cleanup, including early INIT exits and exceptions. SDK safety behavior remains separate. |
| Slow stage was invisible | Only total previous-loop duration was logged. | Add localization, command, mechanism, cue, telemetry and logging-stage times to the file log. `Loop/previousLoggingMs` explicitly describes the previous iteration; all stage keys are milliseconds. |

## Checked without finding a blocking mechanism wait

- Flower bar down/up only sends position commands; it does not sleep or wait for travel. Drive is deliberately capped to **60%** while the bar is down (`MainHorsTeleOp.BAR_DOWN_SPEED_CAP=0.6`). That can feel slower, but cannot alone explain reconnects. The cap is retained.
- The turret uses a time-based estimate, not a blocking servo movement wait. Motor directions, PIDF gains, target RPM, servo positions, lights and auto paths are retained.
- AUTO Hub bulk caching was already enabled for V2; this audit does not claim it was absent. Pinpoint uses its existing I2C update. Gate/servo commands use normal SDK caching; no arbitrary actuator deadband or sleeps were added.
- PsiKit output enqueue uses a nonblocking queue add, not a blocking put. File/server receivers run on a worker. The dangerous wait was cleanup/reset on the caller thread.
- BootSounds only replaces SDK sound IDs once at app startup. It does not play or load audio in the control loop. V2 starts no camera pipeline. Tuner loops are separate OpModes, not calls from V2 TeleOp.

## Validation and remaining diagnosis

Regression checks cover a blocked receiver plus a logging failure, bounded restart behavior, disabled console capture, current-request rate limiting, shared voltage caching, mechanism-exception motor cleanup, stage-key presence, and existing V2 functionality. Four intentional mutations (synchronous failure cleanup, no voltage-cache wiring, no current sample gate, no exception motor cleanup) produced four expected regression failures. Production code was restored before validation. A separate mutation removing queue-full shutdown also fails its regression.

Simulation checks control flow, I/O request counts and outputs. It does not reproduce actual Hub transaction latency, Android GC, RF loss, power brownouts or servo current spikes. No physical speedup or solved-disconnect claim is made.

After deployment, reproduce the symptom and collect the new RLOG plus Robot Controller logcat. Inspect `Robot/loopMs`, `Loop/*`, `Robot/batteryVolts`, `FlowerBar/down`, and any Android/SDK restart, watchdog, USB or radio events. If a receiver stays stuck, telemetry will report logging off/pending; controls continue and a controller-app restart is needed to regain logging. If the Hub reboots, a pre-reboot log ending is not enough to distinguish power, ESD and an app crash without the controller logs.

REV notes that voltage dropping when a mechanism runs can indicate a brownout: https://docs.revrobotics.com/duo-control/troubleshooting-the-control-system/control-hub-troubleshooting
SDK bulk-cache semantics: https://javadoc.io/static/org.firstinspires.ftc/Hardware/12.0.0/com/qualcomm/hardware/lynx/LynxModule.BulkCachingMode.html
