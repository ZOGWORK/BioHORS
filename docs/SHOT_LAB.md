# The Shot Lab

A window on the laptop. Drag the robot round the field and see the ball's flight, the wheel speed and hood to use,
where to point, and how many inches the ball clears the cell's opening by. It runs the same ball physics as the sim
tests (SimLoop's game pieces flying into the real hinged hive), so the window and the tests cannot disagree.

**Nothing here has run on the robot.** It is a sim, matched to 35 real balls shot on 2026-12-31.

## Open it

```
.\gradlew.bat shotLab          (Windows, PowerShell)
./gradlew shotLab              (macOS, Linux)
```

It needs no controller, so it opens on macOS too (`driveSim` does not). The first answer takes about half a second
while Java warms up; after that an answer comes about 5 ms after you let go of the mouse, and the room for error
about 20 ms later.

`.\gradlew.bat shotLab "-Pscreenshot=TeamCode/build/sim/shotlab.png"` writes a picture of the window and closes it.

## What you see

- **Top line, big:** IN or OUT, and the inches to spare. Under it: how far the wheel speed and the aim can be off
  and the ball still goes in ("200 rpm slower or 160 faster; the aim over 6 deg right or over 6 left").
- **The field from above.** Drag the robot (the red or blue box) or the pink aim point. The grey ring is where
  today's robot aims. The coloured squares are a heat map of today's robot (its table speed and its aim point) from
  each spot: green still goes in with the speed 60 rpm off or the aim 1.5 deg off, yellow goes in with less room,
  red misses.
- **From the side** and **from the audience:** both hives, the ball's path, a dot every 0.1 s. Pink: the opening.
- **The opening, as the robot sees it:** the ball's outline where its centre crosses the opening.
- **The numbers:** distance (turret to the cell's middle, the distance the robot's table uses), which way the shot
  points, the wheel speed, the hood, the angle and speed the ball leaves at, the time to the opening, the angle it
  comes down at, and today's robot from the same spot.

While you drag, the path is a quick one (no walls, pale). When you let go, the real physics replaces it.

## The controls

- **Alliance, Cell.** South is the audience's side. Changing either mirrors the robot and aim point across.
- **Robot x, y; Aim point x, y.** Inches from the field's centre: +x toward BLUE's wall, +y away from the audience.
  Type a number and press Enter. The robot stays on its half and outboard of the cell (as `V2ShootingZone` draws
  those lines); the aim point stays on the cell.
- **MANUAL.** Ticked, the whole robot turns to aim, as in MANUAL mode (turret locked forward). Unticked, the robot
  keeps its heading and the turret turns; past 155 deg the screen says so.
- **Fixed hood / Moving hood.** Today the hood does not move (its servo sits at 0, its real angle is not measured;
  the code assumes 21 deg). Fixed is the default. Moving (15 to 25 deg) is for after the re-mesh.
- **Hood angle.** Degrees back from VERTICAL, as in the robot code: 21 means the ball leaves 69 deg above the floor.
- **Wheel speed.** The real robot's rpm.
- **Grip.** How much of the wheel's rim speed the ball leaves with (times two: a ball rolling between a moving wheel
  and a still hood moves at half the rim's speed). The default, 0.4555, makes the sim's speeds the robot's
  (CALIBRATED FROM ROBOT, 2026-12-31).
- **Air drag.** SimLoop's drag number, per inch. 0 is a vacuum, which is what every other sim number was found with.
- **Best shot.** The middle of the speeds that score from here (and, in Moving mode, the hood where that range is
  widest).
- **Best aim.** Of aim points across the cell and toward its opening, the one where the shot and four small errors
  (speed 60 rpm off each way, aim 1.5 deg off each way) score most, then the one with the most inches to spare.
- **Today's aim point / Today's table speed.** Put the robot's own choice back.

## What "inches to spare" means

The cell's opening is its open outer face: 20 in across and 14 in high in the hive's own frame, tilted with the bar
30 deg (the hive resting on its stop), so it faces outward and 30 deg up. Follow the ball's centre along its free
path (the same launch and air drag, nothing to hit) to where it first crosses that face's plane. The spare is the
distance from the centre to the nearest edge of the opening, less the ball's radius (1.4 in). Positive: that much
room between the ball and the rim. Negative: the ball touches the rim, or misses the opening.

**IN or OUT always comes from the physics** (the ball ends up sitting in the cell), never from the spare. They can
disagree: a ball can touch the rim (negative spare) and still drop in, or clear the rim and bounce back out.

## Making it match our robot

The real volleys in `docs/data/robot-volleys.csv` show on the field as circles, one per spot: green all went in,
yellow some, red none. The label is the distance and made / fired. None of the 2026-12-31 volleys has a position
recorded, so they are drawn straight out from the cell at their distance. Click one to put the robot there at its
wheel speed and see what the sim says.

**Test shots panel.** Type the distance (or the turret's x and y, in RED's frame), the wheel's rpm just before the
volley (from the robot's log), and how many went in, went long and fell short. **Save test shot** adds a row at the
end of the CSV; nothing above it changes. The new columns (`x_in, y_in, hood_servo, short, target_rpm, note`) are
optional, so the old rows and `RobotVolleysTest` still read as before.

**Fit grip and drag.** For each volley's spot the sim finds the range of wheel speeds that scores. A ball's real
speed, scaled by the grip and spread a little ball to ball, falls inside that range (in), above it (long) or below
it (short). The fit is the grip and drag that make what the drivers called most likely (the same idea as
`RobotVolleysTest`). It shows:

- how many volleys and balls it used, and from what distances;
- the best grip, and the range of grip that fits about as well, not just one number;
- drag, only if the shots can tell it. A volley whose wheel was more than 150 rpm under its target is left out: the
  wheel, not the air, decided it (the 73 in corner shot on 2026-12-31 was like that: never fit to it).

**What today's shots can tell.** All 35 balls were shot from 49 to 56 in. With no drag, grip 0.4555 fits best (0.446
to 0.463 about as well), which is the Lab's default. With drag, anything from grip 0.446 with no drag to grip 0.503
with drag 0.003 fits about as well: from one distance the two trade off. So the Lab says **"Drag cannot be worked
out yet: shoot from about 40 in and about 65 in"** and keeps drag at 0.

**How many shots drag needs** (`ShotFitTest.howManyShotsPinDragIsPrinted`, made-up shots with drag 0.0015):

- 4 spots (40, 52, 60, 66 in), 2 volleys each at the Lab's speed, 32 balls: drag never worked out (correctly: the
  range that fits is 0 to 0.003).
- The same with a volley 100 rpm under and over as well, 96 balls: worked out in 1 of 5 sessions, and that one was
  wrong (0 to 0.001). Made / missed counts carry little about drag.
- Filming the ball from the side (step 5 below) measures the launch speed and angle directly, and is worth far more.

**Use the fit** puts the fit's grip and drag into the shooter panel.

## Saved spots and the robot's table

- **Add this spot** saves where the turret is, with the aim point, wheel speed and hood on screen. Spots show as blue
  squares, with a line to their aim point. Click one to pick it; **Update** and **Delete** act on the picked one.
  About 12 spots per cell, 12 to 16 in apart, is plenty.
- **Follow the blended aim:** while ticked, dragging the robot sets the aim point, speed and hood from the spots round
  it (nearer spots count more). Nothing is blended further than 8 in from every spot.
- **Copy to the other three cells** mirrors this cell's spots (the other cell is a reflection; the other alliance is
  half a turn about the field's centre) and replaces whatever spots those cells had.
- **Save spots / Load spots:** `docs/data/shot-spots.csv`, one spot a line, readable.
- **Build and check the table:** a 4 in grid over the shooting area, only within 8 in of a spot. Every grid point is
  shot through the real physics. If any misses, the table is **not** exported, and the screen lists where: add or move
  spots there. (Near the hive from the side, one speed cannot cover 8 in with the 21 deg hood; move such spots out.)
- **Export the table for the robot:** writes `TeamCode/src/main/assets/shot-map.csv`, only if the table was built from
  the spots, grip and drag on screen now and every point scored.

**On the robot** (`aim/ShotMap`, a pure reader with no hardware in it): turret position in, wheel rpm, hood and aim
point out, by straight lines between the four grid points round it (at the table's edge, the ones it has, if they carry
at least half the weight). A missing or broken file, a NaN, or a position off the table gives nothing, and the robot
uses today's `ShotTable` and `FieldTargets.shotAimPoint`.

**The switch:** `V2Constants.SHOT_MAP_ENABLED`, **OFF**, also on Panels' Switches page. With it on, the teleop uses the
table only in turret mode with a good position (where today's table follows the position). MANUAL, a lost position and
the Regression TeleOp are never changed. Off, nothing reads the file: `ShotMapOffTest` checks every motor and servo,
every loop, against a trace recorded at the base commit (455ea3a). `ShotMapOnSimTest` checks that with it on the real
teleop scores from six spots, two of them where today's table has the least room. **Never run on the robot.**

Speeds in the file are the real robot's rpm only if the grip was the robot's when it was built (the Lab's default).
After a re-mesh, re-measure the hood and rebuild the table.

## What air drag does to our shots

SimLoop's drag is `a = -k |v| v`, with `k` per inch (`ShotCalcTest` checks the Lab's own path against the physics). For a
pollen `k = 0.5 x air density x Cd x area / mass`. The manual gives the pollen as about 2.8 in across (competition manual
9.8); AndyMark's BIOBUZZ scoring elements page lists "0.055 lbs." for the 2.8 in piece (about 25 g; the page pairs the two
numbers only by their order, so NEEDS CHECKING on a scale). With air at 1.2 kg/m^3 and Cd 0.4 to 0.6 (a smooth ball is
about 0.47), `k` is:

| mass | Cd 0.40 | Cd 0.47 | Cd 0.60 |
|---|---|---|---|
| 20 g | 0.00121 | 0.00142 | 0.00182 |
| 25 g | 0.00097 | 0.00114 | 0.00145 |
| 30 g | 0.00081 | 0.00095 | 0.00121 |

The speeds that score (hood 21 deg, aimed at the middle, RED's south cell, this sim's rpm;
`ShotCalcTest.dragSweepIsPrinted`):

| distance | k = 0 | 0.0005 | 0.0010 | 0.0015 | 0.0020 |
|---|---|---|---|---|---|
| 40 in | 3020-3440 (3230) | 3040-3480 (3260) | 3080-3520 (3300) | 3120-3580 (3350) | 3160-3620 (3390) |
| 52 in | 3020-3360 (3190) | 3060-3420 (3240) | 3100-3480 (3290) | 3140-3560 (3350) | 3200-3620 (3410) |
| 60 in | 3120-3440 (3280) | 3160-3500 (3330) | 3220-3580 (3400) | 3280-3660 (3470) | 3340-3740 (3540) |
| 72 in (45 deg side) | 3280-3580 (3430) | 3340-3660 (3500) | 3400-3760 (3580) | 3480-3840 (3660) | 3560-3940 (3750) |

At a likely drag (about 0.0015) the middle speed rises 120 rpm at 40 in and 230 rpm at 72 in. But the grip was fitted at
52 in, which takes up the 52 in part. Scaled to agree at 52 in, the vacuum sim is then about 40 rpm fast at 40 in, 25 rpm slow
at 60 in and 60 rpm slow at 72 in. The scoring ranges are 300 to 450 rpm wide. So drag matters most for far shots, and by
less than the room the shots already have.

## Where today's table has the least room

RED's south cell, hood 21 deg, the robot's grip, no drag (`ShotLabTest.todaysRoomIsPrinted`; the heat map shows the same):

- **Inside about 44 in of the cell's middle nothing scores with the hood this flat**, at any table's speed: the ball comes
  in too flat to drop in. No table fixes that; the moving hood would.
- **Comp TeleOp, MANUAL (3150 rpm everywhere, how most of 2026-12-31 was shot):** the far corner misses (x -62 to -54,
  y -54 to -62); the band just outside 44 in has little room.
- **Comp TeleOp, turret mode (`ShotTable.rpmAt`):** the far corner has little room (its very corner, -62, -62, misses); so does the 44 to 48 in band,
  most of all from the side.
- **V3 Testing TeleOp (`ShotTable.fixedHoodRpmAt`):** room everywhere outside 44 in.

## Shooting while moving (report only; the robot's number stays 0)

The lead (`AimController.leadAimPoint`) takes `flight time = distance to the aim point / BALL_GROUND_SPEED_IN_PER_S`. From
the Lab's flight times to the opening at the middle speed (hood 21, robot grip, no drag; `ShotLeadTest.theLeadIsPrinted`):

| distance | flight time to the opening | ground speed |
|---|---|---|
| 46 in | 0.51 to 0.55 s | 78 in/s |
| 52 in | 0.59 to 0.61 s | 79 in/s |
| 58 in | 0.66 to 0.67 s | 80 to 81 in/s |
| 64 in | 0.73 s | 82 in/s |

One number fits: **about 79 in/s**. It changes only about 5 % from 46 to 64 in, and a time for each distance scored exactly
the same as the one number. Strafing shots, 9 spots x 4 directions (36 shots), speed set for standing still:

| robot speed | lead off | lead on, 79 in/s | lead on, time by distance |
|---|---|---|---|
| 20 in/s | 8 | 30 | 30 |
| 40 in/s | 3 | 6 | 6 |

At 20 in/s the lead makes most moving shots go in. At 40 in/s it cannot: the lead is limited to 10 deg
(`AimController.MAX_LEAD_RAD`; with 30 deg, 16 of 36 went in), and driving toward or away from the hive changes the range,
which only the wheel speed could fix. **Leave `BALL_GROUND_SPEED_IN_PER_S` at 0 until a real test:** time a shot from a
known distance (distance / time), then shoot while strafing slowly.

## Test shots to ask the team for

1. Shooter Live Tuning first: dpad left runs `shooter` alone, dpad right runs `shooter2` alone. Wiggle the wires. One
   motor may be cutting out.
2. Measure the hood's real angle, with a phone level on its face. Type it into the Lab as the hood angle.
3. Full battery. Square in front of the hive, four pollen each, from about **40, 52, 60 and 66 in**. Twice each. Better:
   at each distance, also one volley 100 rpm under and one 100 rpm over the Lab's speed (see "How many shots drag needs").
4. For each volley write: distance (or x and y), and how many went in, went long, fell short. The robot's log has the
   wheel speed. Type them into the Test shots panel.
5. If possible, film two shots from the side in slow motion with a tape measure in view. That gives the true launch angle
   and speed, which makes the fit far better than made / missed.

No calculator fixes shots that are not the same each time: that comes from the shooter or the transfer.

## Not done, not checked

- The 3D view from behind the robot: not built (the brief said last, and only if everything else was done).
- Nothing here has run on the robot. The Lab has run on Windows only; it loads no GLFW, so it should open on macOS,
  but that is not checked.
- The hood's real angle is not measured; every fixed-hood number assumes 21 deg.
- The pollen's mass is from a vendor listing, paired by order; Cd is a textbook range.
- The shot map has never been built from real test shots; `shot-spots.csv` and `assets/shot-map.csv` do not exist until
  the team makes them in the Lab.
