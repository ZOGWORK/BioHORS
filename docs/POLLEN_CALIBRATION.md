# V2 pollen load calibration

Run **V2 Pollen Load Tuner** in the Tuning group. This is a bench measurement tool, not a calibrated counter.

1. Empty the hopper. INIT leaves the motors off. Press PLAY.
2. With the known load set to **0**, hold the right trigger to freely run intake and transfer. Press **A** to confirm empty and record. Keep holding until Saved appears (0.6 s settling + 3 s sampling).
3. Release the trigger to stop. Add one pollen using the normal loading path, select **1** with dpad up, hold the trigger and press A to confirm and record.
4. Repeat for **2, 3, 4** actual pollen. The label is your confirmed physical count, not an automatic guess. Dpad down selects an earlier count for a repeat. B or releasing the trigger cancels an unfinished capture.
5. Release the trigger, take a photo of all five rows, then STOP. Send the photo or the CSV from `/sdcard/FIRST/pollen-calibration/`. A save error leaves the on-screen results available. Each CSV capture has its own ID; cancelled samples are not saved. Re-recording empty clears loaded rows on screen; use the later capture IDs for that series.
6. Repeat the full series at another battery charge. Keep motor powers/configuration the same. Intake and transfer use the match's actual configured intake powers and directions.

Rows show battery volts, both motor currents in amps, and encoder speeds in **ticks/s**. Live RPM and CSV RPM use the configured motor encoder ratio (also shown); verify that motor configuration before interpreting RPM. Raw ticks/s stay the primary measurement. CSV includes commanded powers, capture IDs, and per-sample seconds. Means and ranges stay on the Driver Station for a photo. Captures require at least 20 valid samples; missing voltage/current readings invalidate samples. An unplugged encoder can still read zero, so verify empty motors physically spin and have nonzero speeds.

The shooter stays off, the gate stays closed, and this OpMode does not command drive, turret or flower bar. Hold the trigger only while loading through the normal path; release it before handling the mechanism. STOP and exceptions stop both motors.

No calibration values are automatically applied. Current code detects **any pollen** from transfer slowdown and **full** from intake current, using PLACEHOLDER thresholds. It does not count 1/2/3. A jam can resemble a full hopper; overlapping/noisy measurements cannot prove a reliable count. Real measurements across battery levels must support any replacement. Battery voltage is recorded as context; instantaneous voltage sag alone is not a pollen count.

## Match lights

No startup colour cycle is added. INIT is purple when the existing pre-match checklist passes, red when it fails (green means only ready to shoot, the team 2026-12-12). This checks readiness without spinning motors; it cannot prove an encoder works at rest.

Teleop priority (the team, 2026-12-12; four colours only): a 5 s solid-blue reset hold (it wins over red), then solid fault red, then steady green when the shot is ready, or purple otherwise (including empty). No automatic on/off blink patterns remain. The turret keeps its own 0.9 s reset hold (`V2TeleOp.RESET_TURRET_HOLD_S`). The endgame and final warning (30 s and 10 s remaining) are gamepad rumbles only, no light. INIT shows purple when all existing checks pass, red otherwise. Auto: green only when a volley is ready to fire or firing, purple otherwise, solid fault red; a full hopper does not change the light, and there are no volley flashes. Manual Systems Check walks through red, green, blue, purple, then off. Both lights share one signal. STOP does not explicitly blank them; the last color can remain.

Motor directions (the team's correction, 2026-12-11): shooter FORWARD, transfer FORWARD. The mistaken transfer-reversal PR #109 was closed unmerged.

The automatic intake/transfer probe at PLAY was already off (`BALL_PROBE_AT_PLAY = false`); it stays off. Normal sensing runs when drivers intake. The shooter still idles at 800 RPM after PLAY as before.
