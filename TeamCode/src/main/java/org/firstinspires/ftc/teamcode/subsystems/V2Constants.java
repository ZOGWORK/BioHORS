package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * The V2 robot's mechanism names and numbers: ONE pollen shooter on a turret, an intake motor
 * (first two stages) and a transfer motor (the rest). No nectar shooter.
 *
 * The shooter's own speed and gains are {@link MechanismConstants#V2_SHOOTER} (V1's pollen speed,
 * gains from the V2 Auto-Tune on the robot, 2026-12-06).
 *
 * Every number carries a provenance label (see AGENTS.md). Nothing V2-specific is measured yet.
 */
public final class V2Constants {

    private V2Constants() {
    }

    // ===== Hardware map names (must match the V2 Robot Controller config) =====
    // NEEDS CONFIRMATION: add these to the V2 configuration on the Control Hub by these names.
    public static final String INTAKE_NAME = "intake";
    public static final String TRANSFER_NAME = "transfer";
    public static final String GATE_NAME = "gate";
    /** SET BY HAND (the team, 2026-12-09): daisy-chained goBILDA RGB lights share one
     *  servo port and one PWM signal. Configure that port as a Servo named "light". */
    public static final String LIGHT_NAME = "light";
    public static final String SHOOTER_NAME = "shooter";
    /** The turret's one servo (an Axon MAX MK2 since 2026-12-26). It was "turretLeft" until 2026-12-28,
     *  but it sits on the right: the robot's configuration must say "turretServo" too. */
    public static final String TURRET_NAME = "turretServo";

    // ===== Motor directions (+ power = pulling in / feeding toward the shooter) =====
    // NEEDS MEASUREMENT: run each on the robot and flip as needed.
    public static DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction TRANSFER_DIRECTION = DcMotorSimple.Direction.FORWARD;
    /** MEASURED (the team, 2026-12-12: FORWARD launches correctly on the robot, "the flywheel,
     *  everything on the code works"). Supersedes the 2026-12-06 note that FORWARD spun it the wrong
     *  way, which was before the motor / encoder change in #110. */
    public static DcMotorSimple.Direction SHOOTER_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // ----- The adjustable-hood shooter's second motor (SecondShooterMotor) -----
    /** True: the shooter wheel has two motors, both 1:1 (the team, 2026-12-24), and "shooter2" copies
     *  "shooter". ON since 2026-12-28 (the team: shooter2 is on the robot and in its configuration): every
     *  OpMode that builds the robot now needs "shooter2" there. The directions still NEED CHECKING, one
     *  motor at a time (Shooter Live Tuning, docs/TUNING.md 8c), and kF and the gains were tuned with ONE
     *  motor: run the V2 Shooter Tuner again. */
    public static boolean SHOOTER_TWO_MOTORS = true;
    public static final String SHOOTER_2_NAME = "shooter2";
    /** The opposite of SHOOTER_DIRECTION: the CAD has the two motors facing opposite ways. NEEDS
     *  CHECKING on the robot (whichever way SHOOTER_DIRECTION ends up, this is the other). */
    public static DcMotorSimple.Direction SHOOTER_2_DIRECTION = DcMotorSimple.Direction.REVERSE;
    /** shooter2's power as a fraction of shooter's, [0, 1]. 1 = the same. SET BY HAND: lower it only if
     *  shooter2 runs hotter or draws clearly more amps than shooter (Shooter Live Tuning shows both). */
    public static double SHOOTER_2_POWER = 1.0;

    // ===== Turret gearing =====
    // One servo with an 80 T spur gear meshing a 20 T pinion on a hex shaft. A 25 T helical gear on that
    // same shaft drives the 100 T helical ring on the turret. The Axon MAX MK2 replaced two goBILDA
    // torque servos on the same gears (the team, 2026-12-26: "everything is the same gear ratio").
    // MEASURED (the team, 2026-12-12): 80 T servo gear, 20 T pinion; the 25 T helical is on the
    // pinion's hex shaft.
    public static final double SERVO_GEAR_TEETH = 80;       // MEASURED (the team, 2026-12-12)
    public static final double PINION_TEETH = 20;           // MEASURED (the team, 2026-12-12)
    public static final double HELICAL_PINION_TEETH = 25;   // MEASURED FROM CAD: STEP "25R@30.00 m=1.7325", 53.5 mm OD
    public static final double TURRET_RING_TEETH = 100;     // MEASURED FROM CAD: STEP "100R@30.00 m=1.7325", 203.5 mm OD
    /** Turret degrees per servo degree: (80/20) x (25/100) = 1.0 with the numbers above. */
    public static final double TURRET_DEG_PER_SERVO_DEG =
            (SERVO_GEAR_TEETH / PINION_TEETH) * (HELICAL_PINION_TEETH / TURRET_RING_TEETH);

    // ===== Turret servo (one Axon MAX MK2, in its normal servo mode) =====
    /** Turret servo travel over its 0..1 command, degrees: the 600-2400 us pulse below at 0.175 deg per
     *  us (SPEC, goBILDA's Axon MAX MK2 page). NEEDS MEASUREMENT: run Servo Range Test on 600-2400 us
     *  and put the angle from position 0 to 1 here. If this is wrong, every aim away from forward is
     *  wrong by the same proportion. */
    public static double SERVO_RANGE_DEG = 315.0;
    /** The turret servo's pulse range. NOT the Axon's full 500-2500 us: on the robot's own Axon, 2500 us
     *  made it spin on and on, while it held still at both ends of 600-2400 us (the team, 2026-12-27,
     *  Servo Range Test). Never widen this with the servo on the turret: it would wind up the wires. */
    public static final double SERVO_PWM_LOW_US = 600.0;
    public static final double SERVO_PWM_HIGH_US = 2400.0;
    /** REVERSE when a rising servo position turns the turret clockwise, so that positive turret degrees
     *  are CCW. FORWARD for the Axon: SET BY HAND (the team, 2026-12-31: on the robot the turret turned to the
     *  opposite side of the hive). It was REVERSE, MEASURED with the old goBILDA servos and never checked with
     *  the Axon. NEEDS CHECKING: Turret Mesh's dpad left must turn the turret left. */
    public static Servo.Direction TURRET_DIRECTION = Servo.Direction.FORWARD;

    /** Servo position with the shooter pointing straight forward (turret 0 deg): the servo's middle, so
     *  it reaches as far left as right. It was 0.633 with the goBILDA servos, whose travel was too short
     *  to be centred. On the robot: mesh the gears again at Turret Mesh's INIT. */
    public static double TURRET_CENTRE_POS = 0.5;
    /** Turret soft limits, degrees, CCW positive seen from above (0 = forward). The servo reaches 157.5
     *  each way on its 600-2400 us pulse (SPEC rate); these stop 2.5 deg short of its ends, leaving 50 deg
     *  straight behind that it cannot aim at. NEEDS CONFIRMATION on the robot that the wires and the frame
     *  clear the shooter at both ends: the left limit was +110 with the old servos. */
    public static double TURRET_MIN_DEG = -155.0;
    public static double TURRET_MAX_DEG = 155.0;
    /** Within this many degrees of the command counts as on target. PLACEHOLDER. */
    public static double TURRET_ON_TARGET_DEG = 2.0;
    /** True: on a PoseSanity fault (off the field, or a jump; latched until an X reset) the teleop's
     *  turret still aims at the cell from the current Pinpoint pose, as long as the Pinpoint is READY
     *  and the pose is a number. It holds only when there is no usable pose at all. The fault is
     *  otherwise unchanged: red light, telemetry, no READY. False: the turret holds its last aim on
     *  any fault, as before. SET BY HAND (the team, 2026-12-12: "always aim at the goal, it just does a
     *  hold"; their log had OFF FIELD latched for 25-70 s at a time). */
    public static boolean TURRET_AIM_THROUGH_POSE_FAULT = true;
    /** False: V2 TeleOp's PoseSanity never faults for OFF FIELD (no red light, no pose telemetry,
     *  READY not blocked); a POSE JUMPED fault and an unusable Pinpoint still count. SET BY HAND (the
     *  team, 2026-12-12: "i dont care if it goes off field": they practise without a full walled
     *  field). The V2 auto has no PoseSanity; V1's teleop keeps its own check on. */
    public static boolean POSE_CHECK_OFF_FIELD = false;
    /** How fast the turret really turns, deg/s, used only to judge when it has arrived (a servo
     *  reports no position). CARRIED OVER from the goBILDA servos on purpose: the Axon is rated faster
     *  (0.14 s per 60 deg at 4.8 V with no load = 428 deg/s, SPEC), but one servo now carries the whole
     *  turret, and too high a number here fires before it has arrived. NEEDS MEASUREMENT: time a full
     *  sweep with the turret on. */
    public static double TURRET_SPEED_DEG_PER_S = 240.0;
    // ===== Servo motion profiles (MotionProfile; the team, 2026-12-29: "all servos need motion profiling") =====
    // The turret, hood and flower bar speed up and slow down instead of being sent whole; the gate snaps (the
    // team, 2026-12-29: "do the gate the same way it was yesterday"). Every speed
    // and acceleration here is a PLACEHOLDER: lower the acceleration if a move still slams, raise it if slow.
    /** False: every servo move is sent whole, as before. Live in Panels (Switches). */
    public static boolean SERVO_PROFILES_ENABLED = true;
    /** The turret's limits, on everything its servo is sent: deg/s and deg/s^2. 180 and 500 (2026-12-30, after
     *  an Axon broke) were too slow for how fast the team turns: more than 10 deg behind for 36 % of the run of
     *  2026-12-31 15:34 (its log), against 19 % at these numbers, replayed. TURRET_QUIET_DEG, not these, is what
     *  keeps a still robot's turret still. A 90 deg turn takes about 0.5 s. PLACEHOLDER. */
    public static double TURRET_MAX_SPEED_DEG_PER_S = 300.0;
    public static double TURRET_MAX_ACCEL_DEG_PER_S2 = 1500.0;
    /** Once on the aim, the turret servo is sent nothing until the aim has moved this far, degrees (0.3 deg
     *  is about a third of an inch at 60 in). PLACEHOLDER: raise it if a still robot's turret still twitches. */
    public static double TURRET_QUIET_DEG = 0.3;
    // ===== Turret jam protection (TurretGuard; the team, 2026-12-30) =====
    /** The Axon's position wire (its fourth, single wire), an Analog Input in the configuration. Not there: no protection. */
    public static final String TURRET_SENSE_NAME = "turretPosition";
    /** False: never let the turret go, whatever the wire says. */
    public static boolean TURRET_JAM_GUARD_ENABLED = true;
    /** The wire's calibration: its volts with the turret forward, and turret degrees per volt (the sign is the
     *  direction). NaN = not calibrated = no protection. NEEDS MEASUREMENT with Turret Mesh, which prints both;
     *  again for every new Axon, and if TURRET_DIRECTION or SERVO_RANGE_DEG changes. */
    public static double TURRET_SENSE_FORWARD_VOLTS = Double.NaN;
    public static double TURRET_SENSE_DEG_PER_VOLT = Double.NaN;
    /** Let go after this long this far from where it should be: jammed, or turning by itself. PLACEHOLDER. */
    public static double TURRET_JAM_DEG = 20.0;
    public static double TURRET_JAM_S = 0.5;
    /** And after this long a little off: pushing on something it cannot move. PLACEHOLDER. */
    public static double TURRET_STALL_DEG = 10.0;
    public static double TURRET_STALL_S = 2.0;
    /** A reading this far past the limits is no reading, degrees. PLACEHOLDER. */
    public static double TURRET_SENSE_MARGIN_DEG = 10.0;
    /** Calibration: how far off a straight line the forward voltage may be, degrees. PLACEHOLDER. */
    public static double TURRET_SENSE_FIT_DEG = 5.0;
    /** The hood ignores a change of position smaller than this, servo units (0.3 deg). PLACEHOLDER. */
    public static double SERVO_QUIET = 0.001;
    /** The flower bar's, servo units per second: DOWN to STOWED takes about 0.5 s. */
    public static double FLOWER_BAR_MAX_SPEED = 2.5;
    public static double FLOWER_BAR_MAX_ACCEL = 15.0;
    /** The hood's, servo units per second (no hood servo is in use yet). */
    public static double HOOD_MAX_SPEED = 2.0;
    public static double HOOD_MAX_ACCEL = 10.0;

    /** Where the turret's pivot sits from the drive centre, inches (robot frame: +x forward, +y
     *  left). MEASURED FROM CAD ("Main Brobot.step", 2026-12-03): the 100 T ring's centre is 0.21 in
     *  behind the drive centre (midway between the four mecanum wheels), on the centreline. */
    public static double TURRET_X_OFFSET_IN = -0.21;
    public static double TURRET_Y_OFFSET_IN = 0.0;
    /** Shooting on the move: the average HORIZONTAL speed of a shot from the turret to the cell,
     *  in/s, relative to the robot (horizontal distance / flight time). With it set, a moving robot's
     *  turret aims ahead of its motion by the ball's flight time (AimController.leadAimPoint, the
     *  same lead V1 uses, limited to AimController.MAX_LEAD_RAD). NEEDS MEASUREMENT: shoot from a
     *  known distance at the teleop's full speed and time the flight (distance / time).
     *  0 = UNSET: the turret aims straight at the cell, as it does now. */
    public static double BALL_GROUND_SPEED_IN_PER_S = 0.0;

    // ===== Flower bar (the V2 robot has one: flowerLeft + flowerRight, the V1 names) =====
    // Optional in the config: without the two servos the robot runs without a flower bar.
    // Positions are the left servo's number; the right one gets the same number and is REVERSE.
    // A higher number folds the bar back toward the turret, a lower one swings it down in front.
    //
    // V2 drives both flower servos on the wide 500-2500 us pulse (FLOWER_BAR_PWM_*), so 0.0 reaches
    // further down than V1's 0.0 (the SDK's default 600-2400 us). The same pulse in microseconds:
    // us = 500 + 2000 * position here, 600 + 1800 * position on V1. ASSUMED goBILDA 2000-series
    // servos like the turret's (SPEC 500-2500 us); NEEDS CONFIRMATION of the flower bar's servo model:
    // a servo that cannot take 500 us stalls against its own end stop at the low end.
    /** Flower bar servos' pulse range, microseconds. SPEC (goBILDA 2000 series), as the turret's. */
    public static final double FLOWER_BAR_PWM_LOW_US = 500.0;
    public static final double FLOWER_BAR_PWM_HIGH_US = 2500.0;
    /** Where the bar sits at INIT and whenever it is stowed. SET BY HAND (the team, 2026-12-06):
     *  as far back as the servo goes, 1.0 (2500 us). History: V1's 0.80 (2040 us) leaned forward
     *  over the front of the frame; 0.86 (2220 us) was the first step back. NEEDS CHECK on the robot
     *  that the bar is not pressed against the turret or the frame here: a servo held against a
     *  stop stalls (heat, current). If it is, bring it forward with V2TeleOp's INIT nudge (dpad down)
     *  and copy the printed number in. */
    public static double FLOWER_BAR_STOWED = 1.0;
    /** Out and low for a flower's opening. SET BY HAND: 0.22 (940 us) since 2026-12-29 (the
     *  team: "way too down", raise it a little). Before that 0.16 (820 us, the team, 2026-12-13): 0.1 (700 us) was still a little too close to the ground. Before it 0.1, 0.1 up from
     *  the servo's end (0.0, 500 us), which went too low on the robot. History: V1's 0.0
     *  (600 us) stopped the brush tilted, short of the floor; then 0.025 and 0.0. NEEDS CHECK on the
     *  robot that the brush clears the floor: pressed into it the servos stall (heat, current) and
     *  can lift the robot's front. Tune with V2TeleOp's INIT nudge (A, then dpad up / down). */
    public static double FLOWER_BAR_DOWN = 0.22;
    /** DOWN raised a little while shooting (autos). V1's PLACEHOLDER 0.15 (870 us), re-scaled to the
     *  wide range: CARRIED OVER, PLACEHOLDER. No V2 OpMode uses it yet. */
    public static double FLOWER_BAR_SHOOTING = 0.245;
    /** One INIT dpad press of V2TeleOp moves the position being tuned this much. SET BY HAND. */
    public static double FLOWER_BAR_NUDGE_STEP = 0.01;

    /** A V2 flower bar position as the V1 number with the same pulse (for V1's bar drawing). */
    public static double flowerBarV1Position(double v2Position) {
        double us = FLOWER_BAR_PWM_LOW_US + (FLOWER_BAR_PWM_HIGH_US - FLOWER_BAR_PWM_LOW_US) * v2Position;
        return (us - 600.0) / 1800.0;   // SPEC: the SDK's default servo pulse, 600-2400 us
    }

    // ===== Hood (adjustable shot angle, "Speed Servo" on 50 T gears in the CAD) =====
    /** Config name of the hood servo, as in the robot's own configuration (read 2026-12-27). Optional:
     *  without it the hood stays where it is. */
    public static final String HOOD_NAME = "hoodServo";
    /** OFF (the team, 2026-12-08): the hood servo was taken off the robot. While false the robot
     *  never looks up or moves a hood servo, and dpad up / a tap of X do nothing to it. Set it back
     *  to true if a hood servo goes back on. */
    public static boolean HOOD_ENABLED = false;
    /** The hood's angle, degrees back from vertical: with the hood servo off this is the FIXED
     *  hood the ball leaves along (90 - 18 = a 72 deg launch); with a servo back on, its angle at
     *  servo position 0. SET FROM SIM (2026-12-09, the team chose from 16-19 deg for the fixed
     *  hood): in physics each degree up from 16 needs about 4 in/s less to score from the far wall
     *  corner and widens the one speed that scores from all three auto spots (16: 4, 17: 6, 18: 8,
     *  19: 10 in/s wide); 19 cannot score from 36 in out, so 18. NEEDS MEASUREMENT: check the built
     *  hood's angle. (V1's fixed hood was 15 deg, MEASURED FROM CAD, and could not reach from the
     *  wall; V2's servo hood was 22 deg at its lowest.) */
    public static double HOOD_MIN_DEG = 18.0;
    /** Hood servo position for the auto's shot, if a hood servo goes back on: 0 = HOOD_MIN_DEG,
     *  the auto's angle. SET FROM SIM (V2HoodSweepTest, physics): position 0 is used because the
     *  hood's travel per servo unit (BioHorsV2Sim.HOOD_TRAVEL_DEG, PLACEHOLDER) is not measured, so
     *  no other position has a known angle. */
    public static double HOOD_AUTO_POS = 0.0;
    /** One dpad up press in V2TeleOp raises the hood this much (servo units; X puts it back to
     *  HOOD_AUTO_POS). SET BY HAND (2026-12-06): a step size for the driver, not a measured angle;
     *  the hood's travel per servo unit is still NEEDS MEASUREMENT. */
    public static double HOOD_TELEOP_STEP = 0.05;
    // ----- The adjustable hood ("Main Zeke V3.step", 2026-12-24) and its shot table (aim/ShotTable) -----
    /** True: V2TeleOp sets the hood angle and the shooter speed from the distance (aim/ShotTable), the
     *  hood servo is looked up, and the autos hold HOOD_AUTO_DEG. ON since 2026-12-29 (the team: the
     *  hood servo is on the robot). A wrong HOOD_POS_AT_15 / HOOD_POS_AT_25 drives the hood into its end
     *  stop. While on, dpad up and a tap of X leave the hood alone. */
    public static boolean SHOT_TABLE_ENABLED = true;
    /** The hood's ends, degrees back from vertical. SPEC (the team, 2026-12-24); 25.0 MEASURED FROM CAD
     *  in the exported pose. */
    public static final double HOOD_STEEP_DEG = 15.0, HOOD_FLAT_DEG = 25.0;
    /** The hood servo's position for the farthest shot (25 deg): the hood's lowest, and where it goes at INIT.
     *  SET BY HAND (the team, on the robot since 2026-12-30: they typed -1, which the SDK sends as 0). It was
     *  0.5 on 2026-12-29. 0 is the servo's end: re-mesh the gear before asking for less. */
    public static double HOOD_POS_AT_25 = 0.0;
    /** Its position for the closest shot (15 deg). SET BY HAND, the same as HOOD_POS_AT_25: the hood stays put
     *  at every distance, as on the robot since 2026-12-30. To move it with the distance again, re-mesh the gear
     *  (Hood Sweep) at a HOOD_POS_AT_25 with room below it: 10 deg of hood is about 0.0333 LESS (worked out from
     *  the gears, 1:1, on a 300 deg servo; NEEDS MEASUREMENT). */
    public static double HOOD_POS_AT_15 = 0.0;
    /** The autos' hood angle while SHOT_TABLE_ENABLED, degrees back from vertical. SET FROM SIM
     *  (ShotTableTest): scores at AUTO_SHOOTER_RPM from the auto spots' 47 to 54 in. */
    public static double HOOD_AUTO_DEG = 19.0;

    /** The V2 autos' flywheel speed (two-tip and one-tip), for the whole auto; each volley adds
     *  VolleySequence's boost on top. SET BY HAND (the team, 2026-12-13, in Panels on the robot: 3150,
     *  "make the RPM higher"; before that 3120, "do the same as teleop"). Before that 3000, SET BY HAND
     *  (the team, 2026-12-12: "auto rpm 3000 ok entirety of auto", on the robot). It was 2830, SET FROM SIM (V2HoodSweepTest,
     *  2026-12-09) at the PLACEHOLDER grip 0.5; the V2 sim now uses ShotModel.V2_GRIP_EFFICIENCY,
     *  calibrated so 3000 rpm gives the same 210 in/s that scored from all three spots. */
    public static double AUTO_SHOOTER_RPM = 3150.0;
    /** The autos' volleys step the flywheel target up a pollen at a time, as teleop's do
     *  (VolleySequence.boostRpmAt: BOOST_RPM_PER_SHOT a pollen, up to BOOST_MAX_RPM). SET BY HAND (the
     *  team, 2026-12-13: the auto's last pollen fell short at 3150 with no boost). The sim flywheel has
     *  no per-shot dip, so there the boost only adds speed: the physics tests turn it off. */
    public static boolean AUTO_VOLLEY_BOOST = true;
    /** The autos' boost step, rpm a pollen after the first. The team's number for one motor (2026-12-13), kept
     *  here because teleop's is off since 2026-12-31. NEEDS CHECKING on the robot with two motors. */
    public static double AUTO_BOOST_RPM_PER_SHOT = 68.0;

    // ===== Gate (one, in front of the shooter) =====
    /** SET BY HAND (the team, 2026-12-21: open a very tiny bit more, 0.7 -> 0.72; 0.7 from 2026-12-06,
     *  0.5 before 2026-12-02). */
    public static double GATE_OPEN = 0.72;
    /** SET BY HAND: 0.0 again (the team, 2026-12-29: "bring the gate closed back"), after 0.2 for part of
     *  that day. Live in Panels (Shots). */
    public static double GATE_CLOSED = 0.0;
    /** TEMPORARY (the team, 2026-12-06, for bench work with the shooter unplugged): true lets B
     *  still open and close the gate while the shooter's encoder is faulted (B moves the gate only;
     *  the Y volley still feeds nothing on a fault). Set it back to false to keep B's gate shut on
     *  a fault. */
    public static boolean GATE_TOGGLE_IGNORES_SHOOTER_FAULT = true;
    /** B (gamepad1 or gamepad2) toggles the gate open and shut in V2 TeleOp. SET BY HAND (the team,
     *  2026-12-13: "disable the B toggle for gate on gamepad 2 and 1"): off, so only the Y volley
     *  opens the gate. On again brings B back. The V3 Testing TeleOp has B whatever this says (the
     *  team, 2026-12-29). */
    public static boolean GATE_TOGGLE_ON_B = false;

    // ===== Indicator lights (goBILDA RGB Indicator Light, PWM) =====
    // SPEC (goBILDA Product Insight #4 for 3118-0808-0002): servo positions for the SDK's DEFAULT
    // 600-2400 us pulse, so the light's port must NOT get a wider PWM range. 0.0 off, 0.277 red,
    // 0.333 orange, 0.388 yellow, 0.444 sage, 0.500 green, 0.555 azure, 0.611 blue, 0.666 indigo,
    // 0.722 violet, 1.0 white.
    /** Default colour: not ready to shoot, no fault (also INIT with the pre-match check passing).
     *  Violet, goBILDA's purple. SPEC. */
    public static double LIGHT_PURPLE = 0.722;
    /** Ready to shoot, and nothing else (the team, 2026-12-12): teleop's READY, the auto's volley
     *  ready or firing. SPEC. */
    public static double LIGHT_GREEN = 0.500;
    /** After an X reset: held steady for LIGHT_RESET_HOLD_S, over red too. SPEC. */
    public static double LIGHT_BLUE = 0.611;
    /** Off: the end of the Systems Check's colour walk. SPEC. */
    public static double LIGHT_OFF = 0.0;
    /** Something badly wrong: a shooter fault or an invalid pose (the turret cannot aim). SPEC. */
    public static double LIGHT_RED = 0.277;
    /** The park cue's second colour: the last LIGHT_PARK_BLINK_S of teleop blink purple and yellow.
     *  SPEC (the chart above). */
    public static double LIGHT_YELLOW = 0.388;
    /** The last this many seconds of teleop the lights blink purple / yellow and show nothing else,
     *  so the drivers know to park. SET BY HAND (the team, 2026-12-13: "the last 10 seconds"). */
    public static double LIGHT_PARK_BLINK_S = 10.0;
    /** Each colour of the park blink, seconds: purple 1 s, yellow 1 s, and so on. SET BY HAND (the
     *  team, 2026-12-13). */
    public static double LIGHT_PARK_BLINK_STEP_S = 1.0;
    /** Teleop: Y does not shoot while the shooter faces away from the hive (the team, 2026-12-31). With the position
     *  lost nobody can tell, so Y shoots. Live on Panels' Switches page. */
    public static boolean Y_NEEDS_HIVE = true;
    /** Facing away: further than this from the hive, degrees. SET BY HAND: the team asked for "in the general
     *  direction, definitely shoot", so only a robot plainly turned away is stopped. */
    public static double Y_FACING_AWAY_DEG = 60.0;
    /** Aimed: within this, degrees, for the green and purple lights and for a Y with the auto-aim held. SET BY HAND: volleys
     *  2.9 deg off went in 4 of 4 on the robot (2026-12-31). */
    public static double Y_AIMED_DEG = 3.0;
    /** Each colour of the shot blink, seconds: an aimed teleop volley that fired at speed goes green, purple, green...
     *  for as long as it fires (the team, 2026-12-31; two blinks from 2026-12-14). The step length is PLACEHOLDER. */
    public static double LIGHT_SHOT_BLINK_STEP_S = 0.15;
    // Five colours (the team): purple, green, blue, red (2026-12-12), and yellow only in the park
    // blink (2026-12-13). No white. Brightness cannot be set: the PWM signal picks the colour only.
    /** How long the light holds blue after an X reset, seconds. SET BY HAND (the team, 2026-12-12:
     *  "blue for 5 seconds"; was 0.9 s). The light only: the turret's own reset hold is
     *  V2TeleOp.RESET_TURRET_HOLD_S. */
    public static double LIGHT_RESET_HOLD_S = 5.0;

    // ===== Hive camera (vision/: a Logitech C270 on the turret, looking the way it shoots) =====
    // It reads the AprilTags under the hive cells: which cell is up, an x / y correction to the
    // Pinpoint's pose, and a trim for the turret. V2 TeleOp only.
    /** For the Comp TeleOp; the Camera TeleOp always asks for the camera. OFF until it is on the robot and the mount numbers below are measured. Off, the webcam
     *  is never looked up and nothing else changes. Read at INIT: after changing it, INIT again. */
    public static boolean HIVE_CAMERA_ENABLED = false;
    /** The webcam's config name. The SDK's default for the first webcam; NEEDS CONFIRMATION. */
    public static final String HIVE_CAMERA_NAME = "Webcam 1";
    /** The lens from the turret's pivot, inches, along the way the turret shoots and to its left; and
     *  above the tiles. PLACEHOLDER, all three: the camera is not mounted. NEEDS MEASUREMENT. */
    public static double HIVE_CAMERA_FORWARD_IN = 3.0;
    public static double HIVE_CAMERA_LEFT_IN = 0.0;
    public static double HIVE_CAMERA_UP_IN = 14.0;
    /** How far the camera looks up from level, degrees: aim the adjustable mount at this. SET FROM SIM
     *  (HiveVisionTest): from every V2ShootingZone spot the up cell's four tags are whole in the
     *  picture, for a lens 12-16 in up and 0-6 in ahead of the pivot; at 30 deg only from some. Past
     *  about 6 ft from the tags they drop out of the bottom of the picture. NEEDS MEASUREMENT once
     *  mounted: the details screen (gamepad1 back) shows the pitch and height the tags give. */
    public static double HIVE_CAMERA_PITCH_UP_DEG = 42.0;
    /** How far the camera looks LEFT of the way the turret shoots, degrees. PLACEHOLDER (mounted
     *  straight). NEEDS MEASUREMENT: the turret's trim takes on any error here one for one. */
    public static double HIVE_CAMERA_YAW_DEG = 0.0;
    /** Use a cell only with this many of its 4 tags read. SET BY HAND: one flat tag can solve two ways. */
    public static int HIVE_MIN_TAGS = 2;
    /** A frame older than this is dropped, seconds. PLACEHOLDER: the C270's delay is not measured. */
    public static double HIVE_MAX_AGE_S = 0.5;
    /** The camera's pitch and roll, worked out from the tags, may be this far from the mount's,
     *  degrees; past it the hive is swinging or the solve is bad. PLACEHOLDER. */
    public static double HIVE_ANGLE_TOLERANCE_DEG = 6.0;
    /** The same for its height, inches. PLACEHOLDER. */
    public static double HIVE_HEIGHT_TOLERANCE_IN = 4.0;
    /** How much of each new correction is taken, 0..1 (1 = no smoothing). PLACEHOLDER. */
    public static double HIVE_FILTER_ALPHA = 0.25;
    /** A position further than this from the one in use is not smoothed in, inches: it is taken only
     *  when HIVE_SNAP_FRAMES frames in a row agree within HIVE_SNAP_AGREE_IN. PLACEHOLDER, all three. */
    public static double HIVE_SNAP_IN = 8.0;
    public static int HIVE_SNAP_FRAMES = 5;
    public static double HIVE_SNAP_AGREE_IN = 4.0;
    /** Frames further apart than this are not "in a row", seconds. PLACEHOLDER. */
    public static double HIVE_SNAP_MAX_GAP_S = 0.5;
    /** No turret trim is learned while the position is still this far off, inches: it would be wrong
     *  by the same sideways distance. PLACEHOLDER. */
    public static double HIVE_TRIM_MAX_POSITION_ERROR_IN = 3.0;
    /** The trim is learned only once the turret's command has held within this many degrees for this
     *  many seconds. PLACEHOLDER. */
    public static double HIVE_TURRET_SETTLE_DEG = 1.5;
    public static double HIVE_TURRET_SETTLE_S = 0.3;
    /** The trim never goes past this, degrees either way. PLACEHOLDER. */
    public static double HIVE_TRIM_MAX_DEG = 15.0;
    // Only the Camera TeleOp (teleop/CameraTeleOp, vision/HiveLocalizer) uses these.
    /** A heading further than this from the one in use must repeat, as HIVE_SNAP_IN, degrees. PLACEHOLDER. */
    public static double HIVE_SNAP_DEG = 8.0;
    /** The camera vouches for the pose by itself this long after a frame it used, seconds. PLACEHOLDER. */
    public static double HIVE_TRACK_S = 0.5;
    /** Nothing seen for this long, and nothing else to aim from: the turret sweeps, seconds. PLACEHOLDER. */
    public static double HIVE_LOST_S = 1.0;
    /** The sweep's speed, degrees a second, and how far it goes each way. 90 was the old
     *  goBILDA servos' reach on the robot; it can go up once the Axon's is measured. PLACEHOLDER; CARRIED OVER. */
    public static double HIVE_SEARCH_DEG_PER_S = 60.0;
    public static double HIVE_SEARCH_MAX_DEG = 90.0;
    /** READY is held back when our cell was seen down this recently, seconds. PLACEHOLDER. */
    public static double HIVE_UP_TRUST_S = 3.0;

    // ===== Teleop speed offset =====
    /** Added to the speed the distance gives (ShotTable), at every distance, with gamepad1's dpad trim on top; rpm, + = faster.
     *  The one number to type for "a bit more" or "a bit less" (the team, 2027-01-01: an adjustment is an offset to the
     *  regression, never a fixed speed). Not the autos, nor the idle. SET BY HAND. Live in Panels (Switches). */
    public static double TELEOP_RPM_OFFSET = 0.0;

    /** False while both hood positions are the same: the hood stays put, and teleop uses ShotTable.FIXED_HOOD_RPM. */
    public static boolean hoodMoves() {
        return Math.abs(HOOD_POS_AT_15 - HOOD_POS_AT_25) > 1e-6;
    }

    // ===== Far shots =====
    /** True: from ShotTable.FAR_FROM_IN out, a Y volley waits for the wheel before the first pollen and after each one. Nearer
     *  than that nothing changes. SET BY HAND (2027-01-01); never run on a robot. Live in Panels (Switches). */
    public static boolean FAR_SHOT_FEED = true;

    // ===== Transfer =====
    /** Transfer power while a teleop volley fires (feeds the shooter), [0, 1]. SET BY HAND (the team, 2026-12-13, tuned on the robot in Panels: grouping "perfect" at these);
     *  0.9 and 0.95 were tried); 0.9 again SET BY HAND (the team, 2026-12-21); full power SET BY HAND (the team, 2026-12-29: two shooter
     *  motors now, so rapid fire); 0.95 SET BY HAND (the team, 2026-12-31: at full power the balls ran together and pulled
     *  the wheel from 3230 to 2655 rpm in one volley); 0.65 SET BY HAND (the team, later on 2026-12-31, in Panels, with
     *  VolleySequence.FIRE_WINDOW_S 2.6): the middle balls missed at 0.95 and 0.8, leaving before the wheel was back; 0.8 again SET BY HAND
     *  (the team, that evening: 0.65 was too slow), with the steadier wheel of kP 0.003;
     *  0.9 with the intake at 1.0 was tried later that evening: the wheel
     *  fell to 2640 to 2850 rpm and the last two balls missed, so 0.8 for both again. */
    public static double TRANSFER_FEED_POWER = 0.8;
    /** Intake power while firing (a volley), [0, 1]. SET BY HAND (the team, 2026-12-21: 0.9; 1.0 from 2026-12-13, tuned on the robot in Panels). Intaking stays at IntakeController.INTAKE_POWER. */
    public static double INTAKE_FEED_POWER = 0.9;   // SET BY HAND (the team, 2026-12-31): 0.8 felt slow; the transfer stays at 0.8
    /** Intake and transfer power while an auto's volley fires, [0, 1]. SET BY HAND (the team, 2026-12-31): the 0.95 teleop
     *  had before the slower feeds. The autos keep it because their gate is open only ScoreCommand's 1.8 s for 4, set for a fast feed. */
    public static double AUTO_FEED_POWER = 0.95;
    /** Transfer power, negated, while outtaking, [0, 1]. SET BY HAND (the team, 2026-12-31): what it was before the slower feed. */
    public static double TRANSFER_OUTTAKE_POWER = 0.95;
    /** Transfer power while intaking but not firing, [0, 1]: pulls pollen up the stages so four
     *  stack against the closed gate. PLACEHOLDER: lower it if the pollen jam against the gate. */
    public static double TRANSFER_INTAKE_POWER = 1.0;

    // ===== Full-hopper detection from the intake motor's current (IntakeCurrentSensor) =====
    // Four pollen stack back to the intake rollers and press on them, so the intake motor draws
    // more current. Fewer than four sit in the transfer stages and barely load the intake, so
    // this tells FULL / NOT FULL, not a count.
    public static final int HOPPER_CAPACITY = 4;            // SET BY HAND: confirmed by the team
    /** Intake current running inward with NO pollen aboard, amps. CALIBRATED FROM ROBOT (the team,
     *  2026-12-12, V2 Pollen Load Tuner, pollen-1062224781.csv): mean 0.94 A (0.89..0.97, n=30, 12.78 V),
     *  intake and transfer at intake power. 1 and 2 pollen read the same (0.95, 0.98 A); 3 read
     *  1.54 A (max 1.68). One run on one battery: repeat at a lower charge. */
    public static double INTAKE_EMPTY_AMPS = 0.94;
    /** Intake current running inward with FOUR pollen stacked, amps. Must be above INTAKE_EMPTY_AMPS.
     *  CALIBRATED FROM ROBOT (same run): mean 4.47 A (4.07..4.74, n=29, 11.50 V). The FULL threshold,
     *  their midpoint 2.71 A, sits between 3 pollen's max 1.68 A and 4 pollen's min 4.07 A. */
    public static double INTAKE_FULL_AMPS = 4.47;
    /** Read only while the intake runs inward at least this hard: the amps above are read at full
     *  power. SET BY HAND. */
    public static double INTAKE_SENSE_MIN_POWER = 0.9;
    /** Ignore this long after the intake starts: a motor starting from rest draws near stall
     *  current, which looks exactly like a full hopper. PLACEHOLDER: NEEDS MEASUREMENT (watch "Intake
     *  amps" settle after starting empty). */
    public static double INTAKE_SENSE_SETTLE_S = 0.4;
    /** A change of verdict must hold this long before it is believed. CARRIED OVER: MAINHORS26's
     *  SPEED_STABLE_HOLD_SECONDS. */
    public static double INTAKE_SENSE_DEBOUNCE_S = 0.15;
    /** Current smoothing per loop, 0..1 (1 = no smoothing). PLACEHOLDER. */
    public static double INTAKE_SENSE_FILTER_ALPHA = 0.3;

    // ===== Saving the battery =====
    // The numbers below come from the robot's own Pollen Load Tuner run (2026-12-12, pollen-1062224781.csv,
    // intake and transfer at full power against the closed gate), means:
    //   pollen           0      1      2      3      4
    //   battery V      12.78  12.56  12.38  12.24  11.50
    //   transfer t/s    2312   1801   1443   1367    797   (per volt, of empty: 1, 0.79, 0.64, 0.62, 0.38)
    //   transfer A      2.28   3.66   4.72   4.81   6.30
    //   intake A        0.94   0.95   0.98   1.54   4.47
    // One run on one battery: NEEDS MEASUREMENT again, and on the new robot.
    /** True: while collecting, the transfer slows with 2 pollen aboard and stops with 3 (PollenStack).
     *  False: full power the whole time the driver collects. SET BY HAND: off (the team, 2026-12-29: the
     *  transfer kept shutting off on the robot; the thresholds below are from the old build). Live in Panels. */
    public static boolean TRANSFER_SAVER_ENABLED = false;
    /** The transfer's empty speed at full power, ticks/s per battery volt. CALIBRATED FROM ROBOT:
     *  2312 at 12.78 V. */
    public static double TRANSFER_EMPTY_TICKS_PER_S_PER_VOLT = 180.9;
    /** Under this fraction of the empty speed, 2 pollen are aboard. CALIBRATED FROM ROBOT: midway
     *  between 1 pollen's 0.79 and 2's 0.64. */
    public static double STACK_TWO_SPEED_FRACTION = 0.72;
    /** At this intake current or more, with 2 known aboard, there are 3, amps. CALIBRATED FROM ROBOT:
     *  midway between 2 pollen's highest 1.01 A and 3 pollen's lowest 1.37 A, read with the transfer at
     *  FULL power. NEEDS MEASUREMENT with it at STACK_TWO_TRANSFER_POWER. */
    public static double STACK_THREE_INTAKE_AMPS = 1.19;
    /** A count must hold this long, seconds, so a pollen passing through is not one. PLACEHOLDER. */
    public static double STACK_HOLD_S = 0.3;
    /** The transfer's collecting power with 2 aboard, [0, 1]. SET BY HAND (the team, 2026-12-24: "maybe 20%"). */
    public static double STACK_TWO_TRANSFER_POWER = 0.2;
    /** V3 Testing TeleOp's drive cap, a fraction of full power. SET BY HAND: no cap (the team, 2026-12-29:
     *  "why is the robot so slow"); 0.7 before, to save the battery. */
    public static double PRACTICE_DRIVE_SCALE = 1.0;

    // ===== Any-pollen detection from the transfer's encoder (TransferBallSensor) =====
    // A pollen in the transfer is pushed against the closed gate and slows it. Uses the intake
    // sensing's min power, settle, debounce and smoothing above.
    /** Transfer encoder speed running inward at full power with NO pollen aboard, ticks/s.
     *  PLACEHOLDER (the sim's free speed): read "Transfer speed" on the robot, empty, and set this
     *  so the line shows 1.00. */
    public static double TRANSFER_EMPTY_TICKS_PER_S = 2800.0;
    /** Under this fraction of the empty speed, a pollen is aboard. PLACEHOLDER: NEEDS MEASUREMENT
     *  (read "Transfer speed" with one pollen aboard; set this between that and 1.00). */
    public static double TRANSFER_LOADED_SPEED_FRACTION = 0.7;

    // ===== Teleop shooter speed =====
    /** The flywheel's speed in teleop with no pollen aboard, rpm: always spinning, so a spin-up
     *  starts part way. SET BY HAND (the team, 2026-12-31, in Panels: "working so well"; 500 from 2026-12-12). */
    public static double SHOOTER_IDLE_RPM = 2000.0;
    /** True: from PLAY the teleop holds the shooter at full speed (MechanismConstants.V2_SHOOTER's
     *  targetRpm plus the trims) all the time and never drops to SHOOTER_IDLE_RPM. False: idle
     *  without pollen, full speed with pollen aboard or a volley. Dpad down still turns it off; INIT
     *  stays off. SET BY HAND (the team, 2026-12-12: idle at 500 rpm until pollen aboard, Y or a
     *  volley; it was true from #121, "keep it at like the 3150"). Live in Panels. */
    public static boolean SHOOTER_ALWAYS_FULL = false;
    /** At PLAY the teleop runs the intake and transfer inward this long to find out whether any
     *  pollen is aboard. SET BY HAND (the team, 2026-12-03: "1 second or something"). */
    public static double BALL_PROBE_S = 1.0;
    /** OFF (the team, 2026-12-08: "I don't need it to do that during teleop"): while false, PLAY
     *  starts with the intake and transfer stopped, and pollen aboard is found only when a driver
     *  runs the intake (or a Y volley spins the shooter up). Set true to bring the PLAY check back. */
    public static boolean BALL_PROBE_AT_PLAY = false;
}
