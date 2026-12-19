# Handoff: "Main manager" chat, Windows -> Mac (2026-12-19)

Paste this into the first message of the new Claude Code chat on the Mac, or tell it to read this file.

## Who / what

- Sushil, FTC team HORS (ZOGWORK org), season 2026-27 BIOBUZZ. Repo: `ZOGWORK/BioHORS`.
- This chat was the "Main manager". It orchestrated sessions, read robot logs, installed builds, drove Panels and made the code PRs.
- `AGENTS.md` (loaded through `CLAUDE.md`) is the project's rulebook. Read it first. It describes the V2 robot in detail.

## Standing rules (these were in Windows-only memory, so they are written out here)

- **Never credit Claude in git.** No `Co-Authored-By: Claude` line, never commit as Claude, and no "Generated with Claude Code" line in PR bodies. Commits use the repo's git user.
- Work on branches and open PRs. **Never push to `main`.**
- **Merge my finished PRs myself** (`gh pr merge N --merge`) **only after Loopy (`loopyreviews-bot`) says 5/5 on the current head.** Never ask to merge. If Loopy finds something, fix it, comment `@loopyreviews-bot review`, and wait.
- If Loopy says it "could not finish", run a self-review gate instead: a 4-agent pass, posted as SELF-REVIEW 5/5.
- Every number carries a provenance label (MEASURED, SET BY HAND, PLACEHOLDER, ...). Never invent values.
- Make every new sim test fail once on purpose (break the code, watch it go red, restore it).
- Don't touch the MAINHORS26 repo. Reading it is fine.
- Never install on the robot while an OpMode is running (check logcat for `$Stop$Robot$`).
- Auto videos are AdvantageScope recordings, never GIFs.
- The Panels 1.0.20 update is ON HOLD.

## Mac setup

- Clone: `gh repo clone ZOGWORK/BioHORS`, then `git checkout claude/teleop-split` (this branch has this file on it).
- Create `local.properties` (git ignores it): `sdk.dir=/Users/<you>/Library/Android/sdk`.
- Java: `export JAVA_HOME="/Applications/Android Studio.app/Contents/jbr/Contents/Home"`.
- Tests and APK: `./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug -q --continue`. Expect 353 run, 7 skipped, 0 failed on main `bd3b865`.
- Robot: Wi-Fi `33950-RC`, then `~/Library/Android/sdk/platform-tools/adb connect 192.168.43.1:5555`. Panels: `http://192.168.43.1:8001`.
- Robot logs: `/sdcard/FIRST/PsiKit/*.rlog` (pull with adb, open in AdvantageScope).

## State of main (`bd3b865`): merged recently

- #163 Servo Range Test OpMode: bench-checks one servo's real travel. The turret only reaches about 180 deg against the 300 deg spec.
- #164 Ivy rewrite: every V2 OpMode runs on Pedro's Ivy command library. Shared commands are in `commands/`; read `commands/README.md` first (loop order, `Scheduler.reset()`, Ivy's traps).
- #165 Lights: steady green ONLY with 4 pollen aboard and READY. A Y volley that fires at speed blinks green twice, then purple. The READY rumble still comes at one pollen.
- #166 Driver screen: short TeleOp telemetry (Shot, Pollen, Shooter, Distance, Turret, problems only). Gamepad1 BACK toggles the calibration details. It is rebuilt every 0.1 s, not every loop.
- None of #164-#166 has been installed or tested on the robot yet. Sushil said he'd install it himself.

## In progress: internal TeleOp clean-up (Sushil said "yes, start")

Branch `claude/teleop-split`. Nothing changed yet except this file. The plan:

1. **Edge helper** (`utilities/Edge`): `rose()`, `fell()`, `changed()`. It replaces `V2TeleOpCommands.Press` and the hand-made "last" booleans in `V2TeleOp` (`faultLast`, `readyLast`, `wasFull`, `firedAtSpeedLast`, `gp2BarLast`, `initALast`).
2. **Split `V2TeleOp` (685 lines)** into parts the loop calls in the same order:
   - `TurretAim` (lastAimDeg, aimHeld, prevHeadingRad, the still-robot hold, the lead);
   - `DriverCues` (fault, READY, FULL and endgame rumbles, the shot blink, the lights);
   - `DriverScreen` (telemetry);
   - `TeleopLog` (the rlog records);
   - optionally a per-loop `TeleopFrame` of shared values.
3. **Prove nothing changed.** Write a TEMPORARY, uncommitted trace test. Run V2TeleOp for thousands of loops with a rich gamepad script (drive, triggers, Y volleys, bumpers, dpad, X double tap and X hold, A, gamepad2's left trigger, back), plus intake and transfer loads, a battery sag and a shooter fault run. Dump every loop's motor powers, servo positions, light and telemetry lines, AND rumbles. Rumbles are visible on the SDK `Gamepad.rumbleQueue` (public `EvictingBlockingQueue<RumbleEffect>`): drain it each tick. Record on main first, refactor, then compare byte for byte. Helpers to copy: `V2TeleOpSimTest.run/startAt/sample`.
4. Full suite, APK, PR, Loopy 5/5, merge.

Ideas for later in the same vein (Sushil wants internal code quality only):
- one `PollenTracker` (EMPTY / SOME / FULL / UNKNOWN) instead of two sensors combined by hand;
- `TwoTipV2Auto` steps as a table of named states with time budgets;
- move the V1 code (about 14 files) to `legacy/` or delete it;
- group `V2Constants` by mechanism.

## Robot work still waiting on Sushil (measurements)

- **Transfer "any pollen" sensor:** `TRANSFER_EMPTY_TICKS_PER_S` 2800 and `TRANSFER_LOADED_SPEED_FRACTION` 0.7 are PLACEHOLDERs. That's why the shooter spins up at random with 0-1 pollen. Read the "Transfer speed" line (details view) empty and with 1 pollen.
- **Turret range:** run Servo Range Test at 500-2500 and 600-2400 and note the real travel. The longer-term plan is the goBILDA 5-turn torque servo on a 1:4 stage for a 360 deg turret.
- Others: ball ground speed (turns on shooting on the move), shooter kP 0.02 (may ring), intake settle time, the Corner Park start pose, the shot-blink speed, and the distance -> rpm table (the "Distance" line / `Shot/distanceIn`).
- PR #132 (old shooter gains) is open and ON HOLD. Leave it.

## Other repos / sessions

- ControlScope (`ZOGWORK/ControlScope`): the installer `Control Scope Setup 1.0.1.exe` was built on Windows and hasn't been run.
- The Windows-side linked sessions (ZEKE / flower-init-back, Control Scope, Questions) are done. They don't carry over.
- Sushil's shared notes live in an Obsidian vault on the Windows PC (`Documents/Obsidian Vault`, `Start here.md`). Never write private ID, tax, health or insurance details into it.
