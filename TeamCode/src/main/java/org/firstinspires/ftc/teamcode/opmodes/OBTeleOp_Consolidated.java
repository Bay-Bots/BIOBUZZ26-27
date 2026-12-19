// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/OBTeleOp_Consolidated.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.opmodes.Flippers.Flip;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.TagLockAndAutoRpm;

import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.List;

/*
 * OB TeleOp Consolidated
 * The mecanum drive, the Limelight tag lock with auto RPM, and the two-motor intake, together in
 * one TeleOp. One driver can do everything on gamepad1; gamepad2 (optional) can run the shooter.
 * The full control sheet is TELEOP_CONTROLS.md at the top of the repository.
 *
 * INIT: X = BLUE alliance, B = RED (starts on the alliance of the last auto; the light shows it until
 *   Play). If an auto ran in the last 5 minutes, the odometry starts where the auto ended.
 *
 * GAMEPAD 1 (the same as before, plus the D-pad and Y)
 *   Left stick            drive and strafe
 *   Right stick           turn
 *   B (hold)              fast mode
 *   X (press)             flippers: UP -> DOWN, press again: DOWN -> UP. Nothing else moves.
 *   Right trigger (RT)    hold: run the intake
 *   Right bumper (RB)     hold: run the intake backwards (wins if RT is held too)
 *   Left trigger (LT)     press: start the motor spin
 *   Left bumper (LB)      press: stop the motor spin (it coasts down)
 *   D-pad up / down       nothing (the RPM trim is on gamepad 2 only, so it can't creep up by accident)
 *   D-pad left / right    hold: turn the turret by hand (turret MANUAL)
 *   Y                     turret back to AUTO (Limelight lock)
 * GAMEPAD 2 (optional operator; nothing here fights gamepad 1)
 *   LT / LB               start / stop the motor spin
 *   A / B / Y             fixed RPM: NEAR / MID / FAR (PRESET_RPM_*)    X: back to auto RPM, trim 0
 *   D-pad up / down       RPM trim +50 / -50, at most MAX_RPM_TRIM (200) either way (shown on the top line)
 *   Right stick (left/right) turn the turret by hand    Right stick button: turret back to AUTO
 *
 * READY TO SHOOT = the motor is within AT_SPEED_TOLERANCE_RPM of its target and the turret is locked
 *   (or the Limelight is down / the turret is manual, so only the speed counts), for READY_CONFIRM_SEC.
 *   Both gamepads rumble twice, the light turns steady green, and the top line of the Driver Hub says READY.
 *
 * The camera turret needs no buttons: it finds the tags and aims at them by itself. If the Limelight
 *   sends nothing, it still searches (by odometry toward the alliance's HIVE when the auto's pose is
 *   known, else sweeping; see ODO_LOOK_SEC for the fallback to full sweeps) and the motor still spins
 *   at DEFAULT_RPM (3800) + trim.
 *
 * DRIVE - the drive from "OB TeleOp + Shooter (Velocity)", copied here unchanged: RobotStructure's
 *   motor setup and driveFromGamepad(), and the fast mode from that TeleOp's loop (held on B here,
 *   because X is the flippers). The only thing left out is RobotStructure looking up the trap
 *   servos ("servoTrapLeft" and "servoTrapRight"), which this TeleOp does not use. Because it is a
 *   copy, changing RobotStructure later does not change this TeleOp.
 *
 * PART A - LIMELIGHT TAG LOCK - from "Limelight Tag Lock + Auto RPM" (LimelightTagLockAutoRpm
 *   explains how it works and how to tune it), with two additions:
 *   - It looks for its alliance's two rows: RED 30-33 and 34-37, BLUE 38-41 and 42-45.
 *   - Tags 30-33 and 34-37 are two separate rows of 4 tags side by side. Whichever tag of a row
 *     the turret follows, it aims at the middle of the row (halfway between the row's 2nd and 3rd
 *     tags), not at the tag itself. See TAG_ROWS and TAG_SPACING_IN.
 *   From Play, the turret searches until it sees a tag, turns to aim at the middle of that tag's
 *   row, and stays locked on. The RGB light never flashes: steady green READY TO SHOOT, yellow aiming
 *   (aligning, or locked while the motor isn't at speed), red searching, violet turret by hand, and off
 *   once the Limelight has sent nothing for 2 s.
 *   The Limelight never holds up INIT or PLAY (see LimelightLink): if it is still booting, the
 *   turret waits and starts once the data comes. The Driver Station's "Limelight" line says whether
 *   the data is coming, and counts dropouts.
 *
 * PART B - AUTO RPM FROM TAG DISTANCE - the same as "Limelight Tag Lock + Auto RPM", except:
 *   - The buttons: the motor does not spin until you press LT, and LB stops it.
 *   - The distance is measured to the middle of the tag's row, where the turret aims.
 *   While it spins, its speed comes from the floor distance (the auto RPM rule in ShooterRpmTable:
 *   3800 RPM at 130 cm, 6 RPM more per cm farther and 6 less per cm closer). Until the camera has
 *   measured a distance (no Limelight, or no tag seen yet) it spins at DEFAULT_RPM (3800). When the
 *   tag is out of view, it keeps the speed for the last distance measured.
 *
 * INTAKE - two motors that always get the same power: RT runs them, RB runs them backwards.
 *
 * FLIPPERS (X) - each press of X flips both flippers: UP -> DOWN, then DOWN -> UP. That's all X does:
 *   the robot doesn't drive by itself and the intake stays on RT and RB. The flippers start UP at
 *   INIT. Their UP and DOWN positions are the ones saved with the Flipper Position Setup TeleOp (see
 *   Flippers.java), shared with the autos.
 *
 * Robot Configuration:
 *   - Drive motors                                 "motorFrontRight", "motorFrontLeft",
 *                                                  "motorBackRight", "motorBackLeft"
 *   - Limelight 3A                                 "limelight"
 *   - goBILDA 5-turn servo that turns the turret   "camServo"
 *   - goBILDA 6000 RPM motor (the motor spin)      "spinMotor"
 *   - goBILDA RGB Indicator Light (optional)       "rgbLight"
 *   - The two intake motors                        "intakeLeft", "intakeRight"
 *   - The two flipper servos (optional: X skips    "flipperLeft", "flipperRight"
 *     any that are missing; see Flippers.java)
 *
 * Before the first run, check:
 *   - the intake motor directions (INTAKE_LEFT_DIRECTION and INTAKE_RIGHT_DIRECTION below)
 *   - the flipper positions: set and save them with the Flipper Position Setup TeleOp (the autos use
 *     the same ones). Until all four are saved, the INIT screen warns.
 *   - the order of the tags in each row and the space between them (TAG_ROWS and TAG_SPACING_IN
 *     below). The Driver Station's "Row check" line measures both when two tags of a row are in view.
 */
@TeleOp(name = "OB TeleOp Consolidated", group = "OB")
public class OBTeleOp_Consolidated extends LinearOpMode {

    // =========================
    // Hardware names (must match the Robot Configuration). The drive motor names are in
    // initDrive(), the same as in RobotStructure.
    // =========================
    private static final String LIMELIGHT_NAME    = "limelight";
    private static final String CAM_SERVO_NAME    = "camServo";
    private static final String MOTOR_NAME        = "spinMotor";
    private static final String LIGHT_NAME        = "rgbLight";
    private static final String INTAKE_LEFT_NAME  = "intakeLeft";
    private static final String INTAKE_RIGHT_NAME = "intakeRight";

    // =========================
    // Buttons (all of them except the sticks are read in intakeInHeld() and the methods after
    // it, so that is the place to change them)
    // =========================
    // A trigger counts as pressed once it is pushed in past this far (0 = let go, 1 = all the way)
    private static final double TRIGGER_PRESSED = 0.5;

    private static final String[] CONTROLS_TEXT = {
            "GP1: sticks drive | B hold fast | X flippers | RT intake | RB intake out",
            "GP1: LT spin ON | LB spin OFF | Dpad left/right turret by hand | Y turret auto",
            "GP2: LT/LB spin on/off | A/B/Y RPM near/mid/far | X auto RPM | Dpad up/down trim (max 200) | R stick turret, R stick btn auto",
    };

    // =========================
    // TeleOp helpers: alliance, odometry, RPM presets/trim, manual turret, READY
    // =========================
    // A pose saved by an auto at most this long ago starts the odometry (PoseStorage)
    private static final double POSE_MAX_AGE_SEC = 300.0;

    // Center of each alliance's HIVE, field inches (MeepMeep: +x right, +y up)
    private static final double RED_HIVE_X = 0.0, RED_HIVE_Y = -12.5;
    private static final double BLUE_HIVE_X = 0.0, BLUE_HIVE_Y = 12.5;

    // Servo position at which the camera looks straight out of the TeleOp FRONT (the shooter side).
    // 0.5 is where the gears were meshed "with the turret pointing straight ahead" (PR #11).
    // CHECK IT with Limelight Doctor (its "camera" line). Only the odometry search uses it.
    private static final double SERVO_POS_FACING_FRONT = 0.5;

    // Search with a pose: aim by odometry for ODO_LOOK_SEC, then one FULL sweep (SWEEP_SEC, below: to the
    // nearer end of the travel, then all the way to the other end), repeat. If an odometry look finds no
    // tag MAX_ODOMETRY_MISSES times in a row while the Limelight is sending data, SERVO_POS_FACING_FRONT
    // (or the pose) must be off: from then on it only sweeps, so it is never worse than plain sweeping.
    private static final double ODO_LOOK_SEC = 3.0;
    private static final double ODO_AIM_SPEED_DEG_PER_SEC = 150.0;
    private static final int MAX_ODOMETRY_MISSES = 2;

    // Turret by hand (D-pad left/right, gamepad2 right stick)
    private static final double MANUAL_TURRET_DEG_PER_SEC = 90.0;
    private static final double STICK_DEADBAND = 0.2;
    // MANUAL starts only after the D-pad/stick is held this long, so a bumped D-pad doesn't take over
    private static final double MANUAL_ENTER_SEC = 0.25;

    // RPM: trim step (D-pad up/down) and the gamepad2 presets (tune these on the practice field)
    private static final double RPM_TRIM_STEP = 50.0;
    // The trim was up to 1000 and on both gamepads: it reached +1000 and the spin ran at 4800 instead of
    // 3800. Now only gamepad 2 trims, at most this much either way, and the top line shows it.
    private static final double MAX_RPM_TRIM = 200.0;
    private static final double PRESET_RPM_NEAR = 3400.0;
    private static final double PRESET_RPM_MID  = ShooterRpmTable.DEFAULT_RPM;
    private static final double PRESET_RPM_FAR  = 4100.0;

    // "At speed": the actual RPM is this close to the target (the same as the auto)
    private static final double AT_SPEED_TOLERANCE_RPM = 100.0;

    // Spin check: the Driver Hub warns once the actual speed has stayed more than SPIN_CHECK_RPM away from
    // the target for SPIN_CHECK_SEC (longer than a spin-up takes)
    private static final double SPIN_CHECK_RPM = 250.0;
    private static final double SPIN_CHECK_SEC = 3.0;

    // The Driver Hub is updated this often (building the text every loop slows the loop)
    private static final double TELEMETRY_PERIOD_SEC = 0.1;

    // =========================
    // DRIVE (copied from RobotStructure, unchanged)
    // =========================
    // --- Tunables ---
    // Stick deadzone. It was 0.05: a gamepad stick that rests a little off center (0.1 or more is common
    // on a worn gamepad) then drove the robot slowly forward by itself. Inside the deadzone a stick counts
    // as centered; past it the power starts from 0, so there is no jump. The INIT screen warns if a stick
    // of gamepad 1 rests past it, and the Driver Hub's "Gamepad 1" line shows what the sticks read.
    private static final double DEADBAND = 0.15;

    // Wheel power under this can't really move the robot. A stick that comes back to rest a little off center
    // after you let go of it (a worn gamepad) still asked for about that much, so after you had driven, the
    // wheels kept turning slowly instead of braking: a drift. A drive command whose biggest wheel power is
    // under this is sent as exactly 0, so the wheels BRAKE. With DEADBAND 0.15 a stick resting up to about
    // 0.38 off center is ignored. The Driver Hub's "Wheel power" line says "braking" when 0 is sent.
    private static final double MIN_DRIVE_POWER = 0.06;
    private static final double EXPO_DRIVE = 2.0; // >1 softens low-end; 1.0 = linear

    // +20% turning speed
    private static final double TURN_BOOST = 1.20;

    // =========================
    // INTAKE
    // =========================
    // Power for RT (in) and RB (backwards), from 0 to 1
    private static final double INTAKE_POWER         = 1.0;
    private static final double INTAKE_REVERSE_POWER = 1.0;

    // Which way each intake motor turns. CHECK THESE BEFORE THE FIRST RUN, with the robot on a
    // stand: hold RT and watch both motors. Flip the one that turns the wrong way. If RT pushes
    // game pieces out instead of pulling them in, flip both. If the two motors turn the same
    // roller (geared or chained together) and one is set the wrong way, they fight each other and
    // the intake hums without turning: let go of RT right away and flip one of them.
    private static final DcMotorSimple.Direction INTAKE_LEFT_DIRECTION  = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction INTAKE_RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;

    // =========================
    // PART A: AprilTag
    // (PART A's settings started as a copy of the ones in LimelightTagLockAutoRpm. Changing them
    // there does not change this TeleOp.)
    // =========================
    private static final int PIPELINE_INDEX = 0;              // Limelight pipeline set up for AprilTags
    // The tags this program looks for: the alliance's two rows (see TAG_ROWS), set by setAlliance()
    private int[] targetTagIds;

    // =========================
    // PART A: Aim at the middle of a row of tags
    // =========================
    // Tags 30-33 and 34-37 are two separate rows of 4 tags side by side. The turret aims at the
    // middle of the row (halfway between its 2nd and 3rd tags), not at the tag it sees. How far to
    // the side of the tag that is, as the camera sees it, is worked out each frame from the
    // Limelight's 3D data (where the camera is compared to the tag), so the aim stays on the middle
    // at any distance and from either side. The end tags (30, 33, 34, 37) are END_TAG_TO_MIDDLE_IN from
    // the middle and the inner tags half a spacing. A tag in no row here is aimed at directly.
    //
    // Each row's tag IDs in order from LEFT to RIGHT, as seen when you face the tags.
    // PLACEHOLDER ORDER, NOT CHECKED ON THE FIELD. With two tags of a row in view, the Driver
    // Station's "Row check" line says whether the order is right. If a row is backwards here, the
    // turret aims past the end of the row instead of at its middle.
    // RED: 30-33 and 34-37, BLUE: 38-41 and 42-45 (shared with the autos: TagLockAndAutoRpm).
    private int[][] tagRows;
    private boolean redAlliance = true;

    // Distance between the centers of two neighboring tags in a row, in inches.
    // PLACEHOLDER: measure it on the field. The "Row check" line also measures it.
    private static final double TAG_SPACING_IN = 6.0;

    // How far the END tags of a row (30, 33, 34, 37) are from the middle of the row, center to center,
    // in inches. The official BIOBUZZ field (the FTC SDK's tag library) puts them 6.5 in from the
    // middle. With 1.5 * TAG_SPACING_IN (9 in), the turret aimed about 2.5 in past the middle whenever
    // it followed an end tag. Raise it if the aim on an end tag stops short of the middle, lower it if
    // it goes past. The auto has the same setting in TagLockAndAutoRpm: change both.
    private static final double END_TAG_TO_MIDDLE_IN = 6.5;

    // Which way the Limelight's 3D data counts sideways. Limelight's documentation says its X
    // points to the right of the tag, as seen when you face the tag: true. Only change this if the
    // "Row check" line says "3D SIDEWAYS IS BACKWARDS". It slightly changes the aim, and the
    // distance to the middle of the row when the robot is off to one side.
    private static final boolean TAG_X_POINTS_RIGHT = true;

    // =========================
    // PART A: Camera servo THESE NEED TO BE MODIFIED SO YOU DONT BREAK THE WHOLE THING
    // =========================
    // Degrees the turret turns when the servo goes from position 0.0 to 1.0. The servo is a
    // goBILDA 2000 Series 5-Turn Dual Mode Servo in servo mode: it turns 0.9 degrees per
    // microsecond of pulse, so the SDK's default 600-2400 us range turns it 1800 * 0.9 = 1620
    // degrees (4.5 turns). Its 60-tooth gear drives the 176-tooth turret gear:
    // 1620 * 60 / 176 = about 552 degrees of turret.
    // It turns the speeds below (in degrees) into servo movement, so close is good enough.
    private static final double SERVO_RANGE_DEG = 1620.0 * 60.0 / 176.0;

    // Servo position the turret starts at. The servo goes here when you press Init, and the
    // search starts here. It is one end of the turret's travel.
    private static final double SERVO_START_POS = 0.32;

    // How far the turret may turn from the start, toward higher servo positions. The search
    // sweeps from the start to this far away and back, and tracking stops at both ends, so the
    // turret never turns more than one full turn (360 degrees) from where it started. From 0.32
    // the servo has room for about 375 degrees of turret that way (only 177 the other way).
    // A tag just past one end is in the same direction as a spot just inside the other end, so
    // the turret swings around and centers it there. Lower it if the Limelight's cable gets tight.
    private static final double TURRET_TRAVEL_DEG = 360.0;

    // Ends of the turret's travel, as servo positions (worked out from the settings above;
    // with 0.32 and 360 degrees: 0.320 to 0.972)
    private static final double SERVO_MIN_POS = SERVO_START_POS;
    private static final double SERVO_MAX_POS = Math.min(1.0, SERVO_START_POS + TURRET_TRAVEL_DEG / SERVO_RANGE_DEG);

    // true: a higher servo position turns the camera to the right (seen from behind the camera).
    // false on the turret, because the servo gear and the turret gear turn opposite ways.
    private static final boolean HIGHER_POSITION_TURNS_RIGHT = false;

    // =========================
    // PART A, Section 1: search
    // =========================
    // Turret sweep speed. At 60, a sweep from one turret limit to the other (360 degrees) takes
    // 6 seconds. Slower = less motion blur: lower it if the camera sweeps past a tag without seeing it.
    private static final double SEARCH_SPEED_DEG_PER_SEC = 60.0;

    // One full sweep after an odometry look (see ODO_LOOK_SEC): 9.5 s with 360 degrees at 60 deg/s
    private static final double SWEEP_SEC =
            1.5 * (SERVO_MAX_POS - SERVO_MIN_POS) * SERVO_RANGE_DEG / SEARCH_SPEED_DEG_PER_SEC + 0.5;

    // =========================
    // PART A, Sections 2 and 3: align and stay locked
    // =========================
    // How hard the servo chases the tag: turn speed (deg/sec) = TRACK_GAIN * tx (deg).
    // Higher follows a moving tag more closely. Too high and the camera swings back and forth
    // across the tag. A slow Limelight pipeline (high resolution, low fps) needs a lower gain.
    private static final double TRACK_GAIN = 5.0;

    // tx this close to zero counts as zero. A servo cannot hold exactly 0.00 degrees.
    // If the servo twitches while locked, or Section 2 never hands over to Section 3, raise this
    // to 1.0: the 5-turn servo's smallest step is about 1.2 degrees of turret (its 4 us deadband).
    private static final double ON_TARGET_DEG = 0.5;

    // Section 2 hands over to Section 3 once the steady tx (see the vibration filter below) has
    // stayed at zero for this long
    private static final double LOCK_CONFIRM_SEC = 0.25;

    // Tag out of sight this long: give up and go back to Section 1. Shorter gaps (blur,
    // something passing in front of the tag) just make the servo wait where it is.
    private static final double LOST_TIMEOUT_SEC = 0.5;

    // Vibration filter. The motors shake the robot, and with it the camera: tx jumps around from
    // one camera frame to the next, and some frames miss the tag. So the decisions "is the turret
    // centered?" (Section 2 locks) and "has the tag moved?" (Section 3 follows) use a steady tx:
    // the median of the last TX_FILTER_FRAMES camera frames (one bad frame cannot move it),
    // averaged over the last TX_AVERAGE_SEC (shaking back and forth around the tag cancels out).
    // The turret still turns by each frame's tx, so it follows a moving tag as quickly as before.
    // With heavy shaking, also raise ON_TARGET_DEG to 1.0. 1 frame and 0 seconds turn the filter off.
    private static final int TX_FILTER_FRAMES = 3;
    private static final double TX_AVERAGE_SEC = 0.25;

    // Longest time step used for one loop, so one slow loop cannot throw the servo a long way
    private static final double MAX_LOOP_SEC = 0.1;

    // =========================
    // PART A: RGB indicator light, the color for each section (any color from RgbIndicatorLight)
    // =========================
    // The light never flashes: one steady color at a time.
    private static final double LIGHT_READY     = RgbIndicatorLight.GREEN;   // READY TO SHOOT
    private static final double LIGHT_AIMING    = RgbIndicatorLight.YELLOW;  // Section 2 or 3, but not READY yet
    private static final double LIGHT_SEARCHING = RgbIndicatorLight.RED;     // Section 1: looking for a tag
    private static final double LIGHT_MANUAL    = RgbIndicatorLight.VIOLET;  // turret by hand, not READY
    private static final double LIGHT_NO_DATA   = RgbIndicatorLight.OFF;     // no Limelight data for 2 s
    // Any change but to READY waits until the new color has been asked for this long in a row, so a
    // dropped camera frame or a tag seen for a moment can't make the light flicker
    private static final double LIGHT_SETTLE_SEC = 0.3;

    // READY needs the speed within AT_SPEED_TOLERANCE_RPM (and the lock) for READY_CONFIRM_SEC in a row.
    // Once READY, it stays READY until the speed is off by more than READY_EXIT_RPM, so a speed wobbling
    // around the tolerance can't flick READY (the light and the rumble) on and off.
    private static final double READY_CONFIRM_SEC = 0.3;
    private static final double READY_EXIT_RPM = 200.0;

    private static final int NO_TAG = -1;

    // =========================
    // PART B: Motor
    // =========================
    // goBILDA 6000 RPM Yellow Jacket: 28 encoder ticks per output shaft revolution (1:1 gearbox)
    private static final double TICKS_PER_REV = 28.0;

    private static final double MAX_RPM = 6000.0;

    // Speed used if LT starts the motor before the camera has measured a distance to a tag (no
    // Limelight, or no tag seen yet). Shared by all the shooting programs: change it in ShooterRpmTable.
    private static final double DEFAULT_RPM = ShooterRpmTable.DEFAULT_RPM;

    // The speed for a distance comes from ShooterRpmTable.autoRpmForFloorDistance(): 3800 RPM at
    // 130 cm, 6 RPM more per cm farther and 6 less per cm closer. Change it there (the autos use it too).

    // Smooths out jitter in the distance reading so the motor speed does not wobble.
    // 1.0 = no smoothing (follows every reading), smaller = smoother but slower to react.
    private static final double DISTANCE_SMOOTHING = 0.3;

    // Readings outside this range are treated as bad data and ignored
    private static final double MIN_VALID_DISTANCE_IN = 2.0;     // 0 means the Limelight sent no 3D data
    private static final double MAX_VALID_DISTANCE_IN = 400.0;

    // Flip to REVERSE if the motor spins the wrong way
    private static final DcMotorSimple.Direction MOTOR_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // =========================
    // Hardware
    // =========================
    // DRIVE
    private DcMotorEx motorFrontRight;
    private DcMotorEx motorFrontLeft;
    private DcMotorEx motorBackRight;
    private DcMotorEx motorBackLeft;

    // INTAKE
    private DcMotorEx intakeLeft;
    private DcMotorEx intakeRight;

    // FLIPPERS
    private Flippers flippers;                        // the two flipper servos (see Flippers.java)

    // PART A and PART B
    private LimelightLink limelight;                  // the Limelight (see LimelightLink)
    private Servo camServo;
    private Servo light;                              // RGB indicator light, or null if not configured
    private DcMotorEx motor;

    // =========================
    // DRIVE and INTAKE state (for the Driver Station)
    // =========================
    private double driveSpeedMult = 0.8;              // the drive's speedMult on the last loop
    private final double[] wheelPower = new double[4]; // FL, FR, BL, BR as last sent, for the Driver Hub
    private double intakePower = 0.0;                 // the power the intake motors were last given

    // =========================
    // FLIPPERS state
    // =========================
    private boolean prevFlipperButton = false;

    // =========================
    // PART A state
    // =========================
    private enum Section { SEARCH, ALIGN, LOCKED }

    private Section section = Section.SEARCH;
    private double servoPosition = SERVO_START_POS;   // where the servo is being told to go
    private int searchDirection = +1;                 // +1: servo position going up, -1: going down
    private boolean goingAround = false;              // swinging around to the far side for a tag
    private double pastTheEndSec = 0;                 // how long the tag has stayed past an end of travel
    private int followedTagId = NO_TAG;               // the tag Sections 2 and 3 aim with. It can change
                                                      // to another tag of the same row (same aim spot).

    // What the camera sees on this loop
    private boolean limelightHasData;
    private LLResultTypes.FiducialResult tag;         // the target tag, or null if it is not in view
    private double aimTx;                             // tx of the spot the turret aims at (the middle of
                                                      // the tag's row), the last time the tag was in view

    // Aim at the middle of the row (see TAG_ROWS)
    private double aimOffsetDeg = 0.0;                // how far right of the tag that spot is, in camera degrees
    private int aimOffsetTagId = NO_TAG;              // the tag aimOffsetDeg was worked out for
    private boolean aimOffsetFresh = false;           // true: worked out from this frame's 3D data
    private String rowCheck = "needs 2 tags of one row in view";   // the last "Row check" result

    private double lightShowing = Double.NaN;         // the color last sent to the light (NaN: none yet)
    private double lightWanted = Double.NaN;          // the color lightColor() asks for (see LIGHT_SETTLE_SEC)
    private double lightWantedSinceSec = 0.0;         // ... since when
    private double readySec = 0.0;                    // how long the READY conditions have held in a row
    private double spinOffSec = 0.0;                  // how long the actual speed has been SPIN_CHECK_RPM off
    private String spinPidfText = "";                 // the spin motor's speed-control numbers (read at INIT)
    private double servoSent = Double.NaN;            // the position last sent to camServo
    private double spinSentTps = Double.NaN;          // the velocity last sent to the spin motor (NaN: stopped)
    private double spinSentSec = -1.0;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime sinceTagSeen = new ElapsedTime();
    private double onTargetSec = 0;                   // how long the steady tx has stayed at zero

    // Vibration filter (see TX_FILTER_FRAMES and TX_AVERAGE_SEC)
    private final ArrayDeque<Double> recentTx = new ArrayDeque<>();        // tx of the last few frames
    private final ArrayDeque<double[]> recentMedians = new ArrayDeque<>(); // {time, median} over TX_AVERAGE_SEC
    private double steadyTx;                          // the filtered tx the sections decide with
    private double lastFrameTime = Double.NaN;        // Limelight's timestamp of the last frame added

    // =========================
    // PART B state
    // =========================
    private enum MotorMode { WAITING_FOR_TAG, AUTO, HOLDING, STOPPED }

    private MotorMode motorMode = MotorMode.STOPPED;
    private double targetRpm = DEFAULT_RPM;
    private boolean prevSpinStart = false;

    private boolean haveDistance = false;    // true once a good distance has been measured
    private double smoothedDistanceIn = 0.0; // filtered distance the RPM is based on
    private double rawDistanceIn = 0.0;      // this loop's reading (0 if none)
    private boolean noDataFromTag = false;   // tag in view but no usable distance from it
    private ShooterRpmTable.DistanceSource distanceSource = ShooterRpmTable.DistanceSource.NONE;
    private double lastTyDeg = 0.0;          // ty of the tag this loop, for the Driver Station

    // =========================
    // TeleOp helpers state
    // =========================
    private List<LynxModule> hubs;
    private PinpointLocalizer localizer;     // null: no pose from an auto (or no "pinpoint")
    private String odometryText = "none";
    private double lastOdometryUpdateSec = -1.0;
    private final ElapsedTime searchTimer = new ElapsedTime();
    private boolean searchingByOdometry = false;
    private int odometryMisses = 0;          // odometry looks in a row that found no tag (MAX_ODOMETRY_MISSES)
    private boolean odometryLookHadData = false;   // the Limelight sent data during this odometry look
    private boolean turretManual = false;
    private double manualHoldSec = 0.0;
    private double rpmTrim = 0.0;
    private double presetRpm = 0.0;          // 0: auto RPM from the distance
    private double actualRpm = 0.0;
    private boolean readyToShoot = false;
    private double lastTelemetrySec = -1.0;
    private final Edge gp1Y = new Edge();
    private final Edge gp2Up = new Edge(), gp2Down = new Edge(), gp2A = new Edge(), gp2B = new Edge();
    private final Edge gp2X = new Edge(), gp2Y = new Edge(), gp2Stick = new Edge();

    /** Rising-edge detector for a button. */
    private static final class Edge {
        private boolean last = true;   // true: a button held at the start doesn't count
        boolean pressed(boolean now) {
            boolean pressed = now && !last;
            last = now;
            return pressed;
        }
    }

    @Override
    public void runOpMode() {
        try {
            runTeleOp();
        } finally {
            // Even if something above fails: stop the Limelight's background threads
            if (limelight != null) limelight.stop();
        }
    }

    private void runTeleOp() {
        // Bulk reads: every motor value of a hub in one read per loop (cleared at the top of each loop)
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        // ALLIANCE: the last auto's, until X (blue) or B (red) is pressed during INIT
        setAlliance(PoseStorage.isRed);

        // DRIVE
        initDrive();

        // INTAKE. BRAKE so the rollers stop right away when you let go.
        intakeLeft = hardwareMap.get(DcMotorEx.class, INTAKE_LEFT_NAME);
        intakeRight = hardwareMap.get(DcMotorEx.class, INTAKE_RIGHT_NAME);
        intakeLeft.setDirection(INTAKE_LEFT_DIRECTION);
        intakeRight.setDirection(INTAKE_RIGHT_DIRECTION);
        intakeLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setIntakePower(0.0);

        // FLIPPERS. They go UP here, like in the auto. If they aren't in the Robot Configuration,
        // the TeleOp still runs, and X skips them.
        flippers = new Flippers(hardwareMap);
        flippers.setFlip(Flip.UP);

        // PART A and PART B (the same as Limelight Tag Lock + Auto RPM)
        // The turret servo is optional too: without it the TeleOp still drives, shoots at the default RPM
        // and reads the Limelight (the Driver Hub says it is missing)
        camServo = hardwareMap.tryGet(Servo.class, CAM_SERVO_NAME);
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);

        // Motor setup. FLOAT so it coasts to a stop instead of slamming the brakes at high RPM.
        motor.setDirection(MOTOR_DIRECTION);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        ShooterRpmTable.applySpinPidf(motor);   // the shared speed control (USE_SPIN_PIDF)
        spinPidfText = ShooterRpmTable.spinPidfText(motor);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMotorDisable();   // output off: coasts (setPower(0) here asks for 0 RPM and brakes)

        // A servo cannot report where it is, so send it to a known position to start from
        sendTurret();

        // The light is optional: tryGet returns null, instead of stopping with an error, if there
        // is no "rgbLight" in the Robot Configuration. Until Play it shows the alliance (red / blue).
        light = hardwareMap.tryGet(Servo.class, LIGHT_NAME);
        setLight(RgbIndicatorLight.OFF);

        // How often telemetry goes to the Driver Station over Wi-Fi. It was 11 ms (about 90 times a
        // second), which keeps the Wi-Fi link busy the whole run. 50 ms (20 times a second) is still
        // smooth to read and is much lighter on the Control Hub's Wi-Fi.
        telemetry.setMsTransmissionInterval(50);

        // Start reading the Limelight. This doesn't wait for it: if it is still booting, its data
        // starts when it's ready, and Play works either way (see LimelightLink).
        limelight = LimelightLink.create(hardwareMap, LIMELIGHT_NAME, PIPELINE_INDEX);

        // ODOMETRY, only if an auto saved where it ended (for the turret's search toward the HIVE)
        initOdometry();

        // Until Play: pick the alliance, show whether the Limelight is sending data. The turret and the
        // flippers already went to their start positions above; everything else waits for Play.
        while (opModeInInit()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            if (gamepad1.x || gamepad2.x) setAlliance(false);
            if (gamepad1.b || gamepad2.b) setAlliance(true);
            setLight(redAlliance ? RgbIndicatorLight.RED : RgbIndicatorLight.BLUE);
            limelight.read();
            telemetry.addLine(String.format(">> %s ALLIANCE (tags %s)   X = BLUE, B = RED",
                    redAlliance ? "RED" : "BLUE", idsText(targetTagIds, " or ")));
            telemetry.addData("Odometry", odometryText);
            telemetry.addData("Limelight", limelight.statusText());
            telemetry.addData("Light", lightText());
            telemetry.addData("Auto RPM", rpmRuleText());
            if (!flippers.bothConfigured()) {
                telemetry.addLine("!! \"flipperLeft\" and \"flipperRight\" must both be in the Robot");
                telemetry.addLine("!! Configuration. X skips the missing ones.");
            }
            if (!flippers.allSaved()) telemetry.addLine(flippers.notSavedWarning());
            if (camServo == null) {
                telemetry.addLine("!! NO \"" + CAM_SERVO_NAME + "\" (Servo) IN THE ROBOT CONFIGURATION: the turret can't turn");
            }
            double stickRest = Math.max(Math.abs(gamepad1.left_stick_x),
                    Math.max(Math.abs(gamepad1.left_stick_y), Math.abs(gamepad1.right_stick_x)));
            if (stickRest > DEADBAND) {
                telemetry.addLine(String.format("!! GAMEPAD 1 STICK READS %.2f. If nobody is touching it, the stick"
                        + " drifts past the deadzone (%.2f) and the robot will creep: use another gamepad.", stickRest, DEADBAND));
            }
            for (String line : CONTROLS_TEXT) telemetry.addLine(line);
            telemetry.update();
            sleep(50);
        }
        loopTimer.reset();
        searchTimer.reset();

        // The motor spin stays off until LT is pressed. Don't count an LT that was already held
        // when Play was pressed.
        motorMode = MotorMode.STOPPED;
        prevSpinStart = spinStartHeld();
        // The same for X: the flippers flip only on a new press after Play
        prevFlipperButton = flipperButtonHeld();
        // Buttons held at Play don't count (the Edge detectors start "held")

        while (opModeIsActive()) {
            // New motor readings for this loop (one bulk read per hub)
            for (LynxModule hub : hubs) hub.clearBulkCache();

            // Seconds since the last loop, so servo speeds do not depend on how fast the loop runs
            double dt = Math.min(loopTimer.seconds(), MAX_LOOP_SEC);
            loopTimer.reset();

            // ODOMETRY (reads the Pinpoint at most every 25 ms; nothing without a pose)
            updateOdometry();

            // FLIPPERS (each press of X flips them up or down)
            updateFlippers();

            // DRIVE
            updateDrive();

            // PART A: Limelight tag lock (or the turret by hand)
            lookForTag();
            updateTurretButtons(dt);

            if (!turretManual) {
                switch (section) {
                    case SEARCH: section1Search(dt); break;
                    case ALIGN:  section2Align(dt);  break;
                    case LOCKED: section3Locked(dt); break;
                }
            }

            sendTurret();

            // PART B: Motor speed from tag distance (LT starts it, LB stops it), presets and trim
            updateRpmButtons();
            updateMotor();
            updateReady(dt);
            updateLight();

            // INTAKE (RT runs it, RB runs it backwards)
            updateIntake();

            if (getRuntime() - lastTelemetrySec >= TELEMETRY_PERIOD_SEC) {
                lastTelemetrySec = getRuntime();
                showTelemetry();
            }
        }

        setDriverPowerZERO();
        setIntakePower(0.0);
        motor.setMotorDisable();   // coast down, like LB (setPower(0) would brake the flywheel hard)
        setLight(RgbIndicatorLight.OFF);
        limelight.stop();
    }

    // =====================================================================================
    // BUTTONS (all of them except the sticks)
    // =====================================================================================
    private boolean intakeInHeld()  { return gamepad1.right_trigger > TRIGGER_PRESSED; }  // RT
    private boolean intakeOutHeld() { return gamepad1.right_bumper; }                     // RB
    private boolean spinStartHeld() { return gamepad1.left_trigger > TRIGGER_PRESSED      // LT (either gamepad)
                                          || gamepad2.left_trigger > TRIGGER_PRESSED; }
    private boolean spinStopHeld()  { return gamepad1.left_bumper || gamepad2.left_bumper; } // LB (either gamepad)
    private boolean fastHeld()      { return gamepad1.b; }                                // B (hold)
    private boolean flipperButtonHeld() { return gamepad1.x; }                            // X (press)

    // =====================================================================================
    // DRIVE - copied from RobotStructure and OB TeleOp + Shooter, unchanged except that fast mode
    // is on B (X is the flippers)
    // =====================================================================================

    /** RobotStructure.init(), without the trap servos. */
    private void initDrive() {
        motorFrontRight = hardwareMap.get(DcMotorEx.class, "motorFrontRight");
        motorFrontLeft  = hardwareMap.get(DcMotorEx.class, "motorFrontLeft");
        motorBackRight  = hardwareMap.get(DcMotorEx.class, "motorBackRight");
        motorBackLeft   = hardwareMap.get(DcMotorEx.class, "motorBackLeft");

        // Make +power = forward for all wheels. Adjust if needed for your build.
        motorFrontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        motorBackRight.setDirection(DcMotorSimple.Direction.REVERSE);

        motorFrontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorFrontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorBackLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorBackRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // The sticks set the wheel powers directly. Set the mode here, so a mode left over from another
        // program (a motor mode stays on the hub between programs) can't keep the wheels turning.
        for (DcMotorEx wheel : new DcMotorEx[] { motorFrontRight, motorFrontLeft, motorBackRight, motorBackLeft }) {
            wheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            wheel.setPower(0.0);
        }
    }

    /** The drive code from OB TeleOp + Shooter's loop(): hold B (X there) for fast mode. */
    private void updateDrive() {
        boolean squaredInputs = true;
        double speedMult = 0.8;
        if (fastHeld()) {
            speedMult = 1.5;
            if (!fastHeld()) {
                speedMult = 0.8;
            }
        } else {
            speedMult = 0.8;
        }
        driveFromGamepad(gamepad1, squaredInputs, speedMult);

        driveSpeedMult = speedMult;   // for the Driver Station
    }

    /**
     * Drive from a gamepad (left stick = translation, right stick X = turn).
     *
     * @param gp the driver gamepad
     * @param squaredInputs true to apply exponential shaping (smoother low speed)
     * @param speedMult overall speed scale (e.g., 1.0 normal, 0.4 slow)
     */
    private void driveFromGamepad(Gamepad gp, boolean squaredInputs, double speedMult) {
        // FTC convention: +y forward, +x right, +r CCW

        // CHANGE #1: flip front/back driving
        double y = -gp.left_stick_y;

        double x = -gp.left_stick_x;   // strafe
        double r = -gp.right_stick_x;  // rotate

        // Deadband
        y = applyDeadband(y, DEADBAND);
        x = applyDeadband(x, DEADBAND);
        r = applyDeadband(r, DEADBAND);

        // Expo shaping (optional)
        if (squaredInputs) {
            y = expo(y, EXPO_DRIVE);
            x = expo(x, EXPO_DRIVE);
            r = expo(r, EXPO_DRIVE);
        }

        // CHANGE #3: increase turn speed by +20%
        r *= TURN_BOOST;

        // Apply speed scale
        y *= speedMult;
        x *= speedMult;
        r *= speedMult;

        // Mecanum mixer
        driveCartesian(x, y, r);
    }

    /** Direct power set by wheel (already normalized/clipped by caller). */
    private void setDriverMotorPower(double frontRight, double frontLeft,
                                     double backRight, double backLeft) {
        wheelPower[0] = Range.clip(frontLeft, -1, 1);
        wheelPower[1] = Range.clip(frontRight, -1, 1);
        wheelPower[2] = Range.clip(backLeft, -1, 1);
        wheelPower[3] = Range.clip(backRight, -1, 1);
        motorFrontRight.setPower(Range.clip(frontRight, -1, 1));
        motorFrontLeft.setPower(Range.clip(frontLeft,  -1, 1));
        motorBackRight.setPower(Range.clip(backRight,  -1, 1));
        motorBackLeft.setPower(Range.clip(backLeft,    -1, 1));
    }

    /** Stop all drive motors. */
    private void setDriverPowerZERO() {
        setDriverMotorPower(0, 0, 0, 0);
    }

    /** Standard mecanum cartesian mixer with normalization. */
    private void driveCartesian(double x, double y, double r) {
        double fl = y + x + r;
        double fr = y - x - r;
        double bl = y - x + r;
        double br = y + x - r;

        // Normalize so the max magnitude is 1.0
        double max = Math.max(1.0,
                Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br))));

        // Too little power to move the robot (like a stick resting a bit off center after you let go): send
        // exactly 0 instead, so the wheels BRAKE rather than turning slowly (see MIN_DRIVE_POWER)
        double largest = Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br))) / max;
        if (largest < MIN_DRIVE_POWER) {
            setDriverPowerZERO();
            return;
        }

        // IMPORTANT: map computed wheel powers to the correct motors.
        // setDriverMotorPower(frontRight, frontLeft, backRight, backLeft)
        setDriverMotorPower(fr / max, fl / max, br / max, bl / max);
    }

    /** 0 inside the deadband; past it, scaled so the output starts at 0 and still reaches 1 at full stick. */
    private static double applyDeadband(double v, double d) {
        if (Math.abs(v) < d) return 0.0;
        return Math.signum(v) * (Math.abs(v) - d) / (1.0 - d);
    }

    /** expo = sign(x)*|x|^p; p>=1.0 */
    private static double expo(double v, double p) {
        double s = Math.signum(v);
        return s * Math.pow(Math.abs(v), p);
    }

    // =====================================================================================
    // INTAKE - RT runs it, RB runs it backwards. RB wins if both are held, so a stuck game piece
    // can be pushed back out without letting go of RT first.
    // =====================================================================================
    private void updateIntake() {
        if (intakeOutHeld()) {
            setIntakePower(-INTAKE_REVERSE_POWER);
        } else if (intakeInHeld()) {
            setIntakePower(INTAKE_POWER);
        } else {
            setIntakePower(0.0);
        }
    }

    /** Both intake motors always get the same power. */
    private void setIntakePower(double power) {
        intakePower = power;
        intakeLeft.setPower(power);
        intakeRight.setPower(power);
    }

    // =====================================================================================
    // FLIPPERS (X) - each new press of X flips both flippers: UP -> DOWN, DOWN -> UP. Nothing else
    // moves. Holding X doesn't flip them again.
    // =====================================================================================
    private void updateFlippers() {
        boolean button = flipperButtonHeld();
        if (button && !prevFlipperButton) {
            flippers.setFlip(flippers.getFlip() == Flip.UP ? Flip.DOWN : Flip.UP);
        }
        prevFlipperButton = button;
    }

    /** Where the flippers are, for the Driver Station. */
    private String flipperText() {
        String text = flippers.getFlip() + " (X flips them)";
        if (!flippers.bothConfigured()) text += " (!! a flipper is missing from the Robot Configuration)";
        if (!flippers.allSaved()) text += " (!! positions not all saved: run Flipper Position Setup)";
        return text;
    }

    // =====================================================================================
    // PART B - AUTO RPM FROM TAG DISTANCE
    // LT starts the motor, LB stops it. While it runs, the speed comes from the floor distance
    // (ShooterRpmTable.autoRpmForFloorDistance: 3800 RPM at 130 cm, +-6 RPM per cm).
    // =====================================================================================
    private void updateMotor() {
        // Measure the distance every loop (even while stopped) so the Driver Station shows it,
        // and so the motor starts at the right speed when LT is pressed
        measureDistance();

        // No Limelight data for LimelightLink.LOST_SEC (2 s): it isn't connected, so forget the last
        // distance and go back to DEFAULT_RPM (3800). A shorter dropout keeps the speed.
        if (limelight.isLost()) haveDistance = false;

        // Edge detection: only react on the moment LT goes from let go -> pressed
        boolean start = spinStartHeld();
        boolean startPressed = start && !prevSpinStart;
        prevSpinStart = start;

        if (spinStopHeld()) {
            // Stop wins over everything else
            motorMode = MotorMode.STOPPED;
        } else if (motorMode == MotorMode.STOPPED && startPressed) {
            // Start. The speed is picked below, the same as while it runs.
            motorMode = MotorMode.WAITING_FOR_TAG;
        }

        if (motorMode != MotorMode.STOPPED) {
            double baseRpm;
            if (haveDistance) {
                // Speed from the distance. With no distance this loop (tag out of view), this is the
                // speed for the last distance measured, so the motor keeps its speed.
                baseRpm = ShooterRpmTable.autoRpmForFloorDistance(smoothedDistanceIn);
                motorMode = (rawDistanceIn > 0.0) ? MotorMode.AUTO : MotorMode.HOLDING;
            } else {
                // No distance measured yet since Play (no Limelight, or no tag seen yet)
                motorMode = MotorMode.WAITING_FOR_TAG;
                baseRpm = DEFAULT_RPM;
            }
            // A gamepad2 preset replaces the auto RPM; the trim adds to either
            if (presetRpm > 0.0) baseRpm = presetRpm;
            targetRpm = Range.clip(baseRpm + rpmTrim, 0.0, MAX_RPM);
        }

        if (motorMode == MotorMode.STOPPED) {
            // Coast: turn the motor's output off. (setPower(0) in RUN_USING_ENCODER asks the hub for 0 RPM,
            // and it brakes the flywheel at full reverse power: a big current spike that sags the battery.)
            // The next setVelocity turns the output back on by itself.
            if (!Double.isNaN(spinSentTps) || getRuntime() - spinSentSec > 0.5) {
                motor.setMotorDisable();
                spinSentTps = Double.NaN;   // the next start sends its speed at once
                spinSentSec = getRuntime();
            }
        } else {
            // Only when the speed changes (or every 0.5 s): one less hub command on most loops
            double tps = rpmToTicksPerSec(targetRpm);
            if (Double.isNaN(spinSentTps) || Math.abs(tps - spinSentTps) >= 1.0 || getRuntime() - spinSentSec > 0.5) {
                motor.setVelocity(tps);
                spinSentTps = tps;
                spinSentSec = getRuntime();
            }
        }
        actualRpm = ticksPerSecToRpm(motor.getVelocity());   // once per loop (bulk read)
    }

    /** Gamepad2 only: D-pad up/down trim, A/B/Y presets, X back to auto RPM and trim 0. */
    private void updateRpmButtons() {
        if (gp2Up.pressed(gamepad2.dpad_up)) {
            rpmTrim = Math.min(rpmTrim + RPM_TRIM_STEP, MAX_RPM_TRIM);
        }
        if (gp2Down.pressed(gamepad2.dpad_down)) {
            rpmTrim = Math.max(rpmTrim - RPM_TRIM_STEP, -MAX_RPM_TRIM);
        }
        if (gp2A.pressed(gamepad2.a)) presetRpm = PRESET_RPM_NEAR;
        if (gp2B.pressed(gamepad2.b)) presetRpm = PRESET_RPM_MID;
        if (gp2Y.pressed(gamepad2.y)) presetRpm = PRESET_RPM_FAR;
        if (gp2X.pressed(gamepad2.x)) {
            presetRpm = 0.0;
            rpmTrim = 0.0;
        }
    }

    /**
     * READY TO SHOOT: spinning, within AT_SPEED_TOLERANCE_RPM of the target, and the turret locked (only
     * the speed counts while the Limelight is down or the turret is by hand), for READY_CONFIRM_SEC in a
     * row. Once READY, the speed may be off by up to READY_EXIT_RPM before it stops being READY. Rumbles
     * once when it becomes ready.
     */
    private void updateReady(double dt) {
        double tolerance = readyToShoot ? READY_EXIT_RPM : AT_SPEED_TOLERANCE_RPM;
        boolean atSpeed = motorMode != MotorMode.STOPPED && Math.abs(actualRpm - targetRpm) <= tolerance;
        boolean lockCounts = camServo != null && !turretManual && !limelight.isLost();
        boolean ready = atSpeed && (!lockCounts || section == Section.LOCKED);
        readySec = ready ? readySec + dt : 0.0;
        spinOffSec = (motorMode != MotorMode.STOPPED && Math.abs(actualRpm - targetRpm) > SPIN_CHECK_RPM) ? spinOffSec + dt : 0.0;
        boolean show = ready && (readyToShoot || readySec >= READY_CONFIRM_SEC);
        if (show && !readyToShoot) {
            gamepad1.rumbleBlips(2);
            gamepad2.rumbleBlips(2);
        }
        readyToShoot = show;
    }

    /**
     * Reads the floor distance to the spot the turret aims at (the middle of the tag's row), in
     * inches, into rawDistanceIn (0 if there is no good reading this loop), and updates the
     * smoothed distance the RPM is based on. Uses ShooterRpmTable's measurement, the same one
     * LimelightTagLockAutoRpm uses, moved over to the middle of the row.
     */
    private void measureDistance() {
        rawDistanceIn = 0.0;
        noDataFromTag = false;
        distanceSource = ShooterRpmTable.DistanceSource.NONE;
        if (tag == null) return;

        // 3D data if the Limelight sends it, otherwise the ty estimate (see ShooterRpmTable)
        ShooterRpmTable.DistanceReading reading = ShooterRpmTable.measureFloorDistance(tag);
        lastTyDeg = tag.getTargetYDegrees();
        double distance = reading.inches;

        // The 3D data also says where the camera is along the row, so measure to the middle of the
        // row instead of to the tag. (Same as ShooterRpmTable's distance for a tag in no row.)
        if (reading.source == ShooterRpmTable.DistanceSource.TAG_3D) {
            Position camera = cameraFromTagInches(tag);
            if (camera != null) {
                distance = Math.hypot(sidewaysFromTag(camera) - inchesToRowMiddle(tag.getFiducialId()), camera.z);
            }
        }

        // (written this way so a NaN from bad 3D data counts as bad too)
        if (!(distance >= MIN_VALID_DISTANCE_IN && distance <= MAX_VALID_DISTANCE_IN)) {
            noDataFromTag = true;
            return;
        }

        rawDistanceIn = distance;
        distanceSource = reading.source;
        if (!haveDistance) {
            smoothedDistanceIn = distance;   // first reading: start the filter right there
            haveDistance = true;
        } else {
            smoothedDistanceIn += DISTANCE_SMOOTHING * (distance - smoothedDistanceIn);
        }
    }

    /** The auto RPM rule, for the Driver Station. */
    private static String rpmRuleText() {
        return ShooterRpmTable.autoRpmRuleText() + String.format(", %.0f RPM with no distance", DEFAULT_RPM);
    }

    private static double rpmToTicksPerSec(double rpm) {
        return (rpm * TICKS_PER_REV) / 60.0;
    }

    private static double ticksPerSecToRpm(double tps) {
        return (tps * 60.0) / TICKS_PER_REV;
    }

    // =====================================================================================
    // PART A, SECTION 1 - SEARCH
    // The servo slowly sweeps the camera until it sees one of the tags in TARGET_TAG_IDS (30-37).
    // =====================================================================================
    private void section1Search(double dt) {
        // While swinging around to the far side for a tag (see goAroundTheOtherWay), ignore tags
        // until the turret is past the middle of its travel
        if (goingAround && (searchDirection > 0 ? servoPosition >= MIDDLE_POS : servoPosition <= MIDDLE_POS)) {
            goingAround = false;
        }
        if (tag != null && goingAround) clearFilter();
        else if (tag != null) {
            // Found one. Remember which, so Sections 2 and 3 stay on this tag's row.
            if (searchingByOdometry) odometryMisses = 0;   // the odometry aim works
            searchingByOdometry = false;
            odometryLookHadData = false;
            followedTagId = tag.getFiducialId();
            onTargetSec = 0;
            pastTheEndSec = 0;
            section = Section.ALIGN;
            return;
        }

        // A short dropout: wait here instead of sweeping past a tag the camera cannot report. Once the
        // Limelight has sent nothing for LimelightLink.LOST_SEC (or never has), keep searching anyway:
        // the turret never sits dead, and it finds the tags as soon as the data comes back.
        if (!limelightHasData && !limelight.isLost()) return;

        // With a pose from the auto: point the camera at the HIVE by odometry for ODO_LOOK_SEC, then one
        // full sweep (SWEEP_SEC, in case the pose or SERVO_POS_FACING_FRONT is off), and so on. Always by
        // odometry while the Limelight is down. After MAX_ODOMETRY_MISSES looks in a row that found no
        // tag while the Limelight was sending data, only sweeping.
        double odometryTarget = (goingAround || odometryMisses >= MAX_ODOMETRY_MISSES)
                ? Double.NaN : odometryServoTarget();
        boolean byOdometry = !Double.isNaN(odometryTarget)
                && (limelight.isLost() || searchTimer.seconds() % (ODO_LOOK_SEC + SWEEP_SEC) < ODO_LOOK_SEC);
        if (byOdometry) {
            if (limelightHasData) odometryLookHadData = true;
            searchingByOdometry = true;
            moveTurretToward(odometryTarget, ODO_AIM_SPEED_DEG_PER_SEC, dt);
            return;
        }
        if (searchingByOdometry) {
            // The odometry look ended with no tag: count the miss if the camera was sending data, then
            // sweep the whole travel, nearer end first
            if (odometryLookHadData) odometryMisses++;
            odometryLookHadData = false;
            searchingByOdometry = false;
            searchDirection = (servoPosition - SERVO_MIN_POS <= SERVO_MAX_POS - servoPosition) ? -1 : +1;
        }

        servoPosition += searchDirection * SEARCH_SPEED_DEG_PER_SEC * dt / SERVO_RANGE_DEG;

        // Turn around at each end of the sweep
        if (servoPosition >= SERVO_MAX_POS) {
            servoPosition = SERVO_MAX_POS;
            searchDirection = -1;
        } else if (servoPosition <= SERVO_MIN_POS) {
            servoPosition = SERVO_MIN_POS;
            searchDirection = +1;
        }
    }

    // =====================================================================================
    // PART A, SECTION 2 - ALIGN
    // The servo constantly adjusts its position to make tx = zero degrees, where tx is the tx of
    // the middle of the tag's row (see TAG_ROWS), not of the tag itself.
    // =====================================================================================
    private void section2Align(double dt) {
        if (tagIsLost()) {
            goBackToSearch();
            return;
        }
        // Out of sight for a moment (shaking can make the camera miss a few frames): hold still.
        // The on-target count waits instead of starting over, so missed frames cannot block the lock.
        if (tag == null) return;

        // The turret is pressed against an end of its travel and the tag has stayed well past it:
        // swing around and center it from the other side, one turn around
        if (shouldGoAround(dt)) {
            goAroundTheOtherWay();
            return;
        }

        // Turn by this frame's tx, so the turret keeps up with a moving tag
        turnToward(aimTx, dt);

        // Locked once the steady tx has stayed at zero for LOCK_CONFIRM_SEC. A tag just past the
        // end the turret is pressed against counts too: the turret is as close as it can get.
        double past = degreesPastTheEnd();
        boolean centered = Math.abs(steadyTx) <= ON_TARGET_DEG || (past > 0 && past <= GO_AROUND_DEG);
        if (centered) onTargetSec += dt;
        else onTargetSec = 0;
        if (onTargetSec >= LOCK_CONFIRM_SEC) section = Section.LOCKED;
    }

    // =====================================================================================
    // PART A, SECTION 3 - LOCKED
    // The target is locked. If any movement occurs, the servo keeps the camera on target.
    // =====================================================================================
    private void section3Locked(double dt) {
        if (tagIsLost()) {
            goBackToSearch();
            return;
        }
        if (tag == null) return;   // out of sight for a moment: hold still

        // The robot turned the tag well past an end of the turret's travel: swing around and find
        // it from the other side, one turn around, instead of pressing against the end
        if (shouldGoAround(dt)) {
            goAroundTheOtherWay();
            return;
        }

        // The steady tx only leaves zero when the tag or the robot really moves (shaking alone
        // averages out), and only then does the turret turn to follow.
        if (Math.abs(steadyTx) > ON_TARGET_DEG) turnToward(aimTx, dt);
    }

    // =====================================================================================
    // PART A - shared by the sections
    // =====================================================================================

    /**
     * Reads the newest Limelight result, picks out the tag the current section wants, and works
     * out aimTx: the tx of the spot the turret aims at, the middle of that tag's row.
     */
    private void lookForTag() {
        LLResult result = limelight.read();   // null while the Limelight isn't sending data
        limelightHasData = result != null;

        List<LLResultTypes.FiducialResult> tagsInView = limelightHasData ? result.getFiducialResults() : null;
        tag = findTag(tagsInView);
        if (tag == null) return;

        // Sections 2 and 3 may switch to another tag of the same row: it aims at the same spot
        if (section != Section.SEARCH) followedTagId = tag.getFiducialId();

        aimTx = tag.getTargetXDegrees() + aimOffsetFor(tag);
        if (!isFinite(aimTx)) {
            tag = null;   // a bad number from the Limelight: count the tag as not in view this frame
            return;
        }
        sinceTagSeen.reset();
        checkRow(tagsInView);

        // The SDK can read the Limelight more often than the camera takes pictures, so the same frame
        // can come back more than once. Add each camera frame to the vibration filter only once.
        // (A timestamp of 0 means the Limelight did not send one: then every reading counts.)
        double frameTime = result.getTimestamp();
        if (frameTime == 0 || frameTime != lastFrameTime) addToFilter(aimTx);
        lastFrameTime = frameTime;
    }

    /**
     * Adds one camera frame's tx to the vibration filter and updates steadyTx: the median of the
     * last TX_FILTER_FRAMES frames, averaged over the last TX_AVERAGE_SEC.
     */
    private void addToFilter(double tx) {
        recentTx.addLast(tx);
        while (recentTx.size() > TX_FILTER_FRAMES) recentTx.removeFirst();

        double[] sorted = new double[recentTx.size()];
        int i = 0;
        for (double value : recentTx) sorted[i++] = value;
        Arrays.sort(sorted);
        int middle = sorted.length / 2;
        double median = (sorted.length % 2 == 1) ? sorted[middle] : (sorted[middle - 1] + sorted[middle]) / 2.0;

        double now = getRuntime();
        recentMedians.addLast(new double[] { now, median });
        while (now - recentMedians.peekFirst()[0] > TX_AVERAGE_SEC) recentMedians.removeFirst();
        double sum = 0;
        for (double[] frame : recentMedians) sum += frame[1];
        steadyTx = sum / recentMedians.size();
    }

    /** The wanted tag, or null. If more than one is in view, the best one (see isBetter). */
    private LLResultTypes.FiducialResult findTag(List<LLResultTypes.FiducialResult> tags) {
        if (tags == null) return null;

        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult candidate : tags) {
            if (!isWanted(candidate.getFiducialId())) continue;
            if (best == null || isBetter(candidate, best)) best = candidate;
        }
        return best;
    }

    /**
     * Section 1 wants any tag in TARGET_TAG_IDS. Sections 2 and 3 want only the tags of the row
     * they are following (every tag of a row aims at the same spot, the middle of the row), so the
     * camera does not jump to the other row when both are in view.
     */
    private boolean isWanted(int tagId) {
        boolean isTarget = false;
        for (int targetId : targetTagIds) {
            if (tagId == targetId) isTarget = true;
        }
        return isTarget && (section == Section.SEARCH || inSameRow(tagId, followedTagId));
    }

    /**
     * Which of two wanted tags to use. Section 1: the bigger (closer) one. Sections 2 and 3: the
     * one nearer the middle of the row (it stays in view while the turret aims at the middle, and a
     * TAG_SPACING_IN that is a little off moves its aim the least), then the one used on the last
     * loop (so the aim does not switch back and forth between the two middle tags), then the bigger.
     */
    private boolean isBetter(LLResultTypes.FiducialResult a, LLResultTypes.FiducialResult b) {
        if (section != Section.SEARCH) {
            double aFromMiddle = Math.abs(inchesToRowMiddle(a.getFiducialId()));
            double bFromMiddle = Math.abs(inchesToRowMiddle(b.getFiducialId()));
            if (aFromMiddle != bFromMiddle) return aFromMiddle < bFromMiddle;
            if (a.getFiducialId() == followedTagId) return true;
            if (b.getFiducialId() == followedTagId) return false;
        }
        return a.getTargetArea() > b.getTargetArea();
    }

    // =====================================================================================
    // PART A - aim at the middle of the row (see TAG_ROWS)
    // =====================================================================================

    /**
     * How many degrees to the right of the tag, in the camera's picture, the middle of its row is
     * (negative: to the left). Worked out from the Limelight's 3D data. A frame without 3D data
     * keeps the last answer for the same tag; with no 3D data for this tag yet, it is 0 and the
     * turret aims at the tag itself.
     */
    private double aimOffsetFor(LLResultTypes.FiducialResult tag) {
        int id = tag.getFiducialId();
        Position camera = cameraFromTagInches(tag);
        double offset = camera == null ? Double.NaN : degreesToRowMiddle(camera, inchesToRowMiddle(id), tag.getTargetYDegrees());
        aimOffsetFresh = isFinite(offset);
        if (aimOffsetFresh) {
            aimOffsetDeg = offset;
            aimOffsetTagId = id;
        } else if (aimOffsetTagId != id) {
            aimOffsetDeg = 0.0;
            aimOffsetTagId = NO_TAG;
        }
        return aimOffsetDeg;
    }

    /**
     * Degrees from the tag to the middle of its row, as the camera sees them: positive if the
     * middle is to the right of the tag in the picture.
     *
     * @param camera     where the camera is compared to the tag (cameraFromTagInches)
     * @param toMiddleIn how far right of the tag the middle of the row is (inchesToRowMiddle)
     * @param tyDeg      the tag's ty
     */
    private static double degreesToRowMiddle(Position camera, double toMiddleIn, double tyDeg) {
        if (toMiddleIn == 0.0) return 0.0;

        // Seen from above: the camera is "right" inches to the right of the tag and "out" inches
        // out from the wall. The angle between the tag and the middle, along the floor:
        double right = sidewaysFromTag(camera);
        double out = Math.abs(camera.z);
        double alongFloor = Math.atan2(toMiddleIn - right, out) - Math.atan2(-right, out);

        // The camera looks up (or down) at the tags, which makes a sideways angle look a little
        // different in its picture: scale by the cosine of the angle up to the tag, over the
        // cosine of ty. (A level camera: no change. A camera tilted up at the tag: a bit smaller.)
        double floor = Math.hypot(camera.x, camera.z);
        double cosUp = floor / Math.hypot(floor, camera.y);
        return Math.toDegrees(alongFloor) * cosUp / Math.cos(Math.toRadians(tyDeg));
    }

    /**
     * How far right of the tag (as seen when you face the tags) the middle of its row is, in
     * inches. In a row of 4 the end tags are END_TAG_TO_MIDDLE_IN from the middle and the inner tags
     * half a spacing. 0 for a tag in no row.
     */
    private double inchesToRowMiddle(int tagId) {
        int[] row = rowOf(tagId);
        if (row == null) return 0.0;
        int place = placeInRow(row, tagId);
        double toMiddle = ((row.length - 1) / 2.0 - place) * TAG_SPACING_IN;
        // The end tags: END_TAG_TO_MIDDLE_IN, toward the middle
        if (place == 0 || place == row.length - 1) toMiddle = Math.signum(toMiddle) * END_TAG_TO_MIDDLE_IN;
        return toMiddle;
    }

    /** The row in TAG_ROWS that a tag is in, or null if it is in none. */
    private int[] rowOf(int tagId) {
        for (int[] row : tagRows) {
            if (placeInRow(row, tagId) >= 0) return row;
        }
        return null;
    }

    /** Where a tag is in a row, counting from 0 at the left end, or -1 if it is not in the row. */
    private static int placeInRow(int[] row, int tagId) {
        for (int i = 0; i < row.length; i++) {
            if (row[i] == tagId) return i;
        }
        return -1;
    }

    /** True if two tags are the same tag, or are in the same row. */
    private boolean inSameRow(int tagA, int tagB) {
        if (tagA == tagB) return true;
        int[] row = rowOf(tagA);
        return row != null && row == rowOf(tagB);
    }

    /**
     * Where the camera is compared to the tag, from the Limelight's 3D data (its "camera pose in
     * target space"), in inches: x sideways along the wall, y down, z out from the wall. null if the
     * Limelight sent no 3D data for the tag. The same reading ShooterRpmTable measures distance with.
     */
    private static Position cameraFromTagInches(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getCameraPoseTargetSpace();
        if (pose == null || pose.getPosition() == null) return null;

        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        // All zeros means the Limelight did not send 3D data for this tag
        if (p.x == 0.0 && p.y == 0.0 && p.z == 0.0) return null;
        return p;
    }

    /** How far right of the tag the camera is, as seen when you face the tag (see TAG_X_POINTS_RIGHT). */
    private static double sidewaysFromTag(Position camera) {
        return TAG_X_POINTS_RIGHT ? camera.x : -camera.x;
    }

    /**
     * The "Row check" on the Driver Station. With two or more tags of the tag's row in view, it
     * takes the two that are farthest apart in TAG_ROWS and checks the settings against them:
     *   - order: the one listed first in TAG_ROWS should be farther left in the camera's picture
     *   - 3D sideways: the 3D data should put the camera farther right of the left tag than of the
     *     right one (TAG_X_POINTS_RIGHT)
     *   - spacing: how far apart the 3D data puts the two tags, over the spacings between them
     * The result stays on the Driver Station until the next time two tags of a row are in view.
     */
    private void checkRow(List<LLResultTypes.FiducialResult> tagsInView) {
        int[] row = rowOf(tag.getFiducialId());
        if (row == null) return;

        LLResultTypes.FiducialResult first = null;   // the one in view listed first in TAG_ROWS
        LLResultTypes.FiducialResult last = null;    // ... and last
        for (LLResultTypes.FiducialResult t : tagsInView) {
            int place = placeInRow(row, t.getFiducialId());
            if (place < 0) continue;
            if (first == null || place < placeInRow(row, first.getFiducialId())) first = t;
            if (last == null || place > placeInRow(row, last.getFiducialId())) last = t;
        }
        if (first == null || first.getFiducialId() == last.getFiducialId()) return;

        int spacings = placeInRow(row, last.getFiducialId()) - placeInRow(row, first.getFiducialId());
        boolean orderRight = first.getTargetXDegrees() < last.getTargetXDegrees();
        String text = String.format("tags %d and %d: %s", first.getFiducialId(), last.getFiducialId(),
                orderRight ? "order OK" : "ORDER IS BACKWARDS (reverse this row in TagLockAndAutoRpm RED_TAG_ROWS/BLUE_TAG_ROWS)");

        Position cameraFromFirst = cameraFromTagInches(first);
        Position cameraFromLast = cameraFromTagInches(last);
        if (cameraFromFirst == null || cameraFromLast == null) {
            rowCheck = text + ", no 3D data to measure the spacing";
            return;
        }

        // From the tag on the left in the picture, the camera should be farther right
        double fartherRightOfLeftTag = orderRight
                ? sidewaysFromTag(cameraFromFirst) - sidewaysFromTag(cameraFromLast)
                : sidewaysFromTag(cameraFromLast) - sidewaysFromTag(cameraFromFirst);
        text += fartherRightOfLeftTag > 0
                ? ", 3D OK"
                : ", 3D SIDEWAYS IS BACKWARDS (set TAG_X_POINTS_RIGHT to " + !TAG_X_POINTS_RIGHT + ")";

        double spacing = Math.abs(cameraFromFirst.x - cameraFromLast.x) / spacings;
        boolean spacingRight = Math.abs(spacing - TAG_SPACING_IN) <= 0.1 * TAG_SPACING_IN;
        rowCheck = text + String.format(spacingRight
                ? ", spacing %.1f in (TAG_SPACING_IN %.1f)"
                : ", SPACING %.1f in, BUT TAG_SPACING_IN IS %.1f", spacing, TAG_SPACING_IN);
    }

    /**
     * Turns the camera toward the tag. The turn speed is proportional to tx, so the camera
     * moves quickly when the tag is far off center and eases to a stop as tx reaches zero.
     */
    private void turnToward(double txDegrees, double dt) {
        if (!isFinite(txDegrees)) return;
        double degreesRight = TRACK_GAIN * txDegrees * dt;
        double positionChange = degreesRight / SERVO_RANGE_DEG;
        if (!HIGHER_POSITION_TURNS_RIGHT) positionChange = -positionChange;

        servoPosition = Range.clip(servoPosition + positionChange, SERVO_MIN_POS, SERVO_MAX_POS);
    }

    /**
     * The light's color right now (see the LIGHT_ settings): steady green READY, yellow aiming, red
     * searching, violet turret by hand, off with no Limelight data for 2 s. A short dropout (a late camera
     * frame) keeps the color: only LimelightLink.isLost() turns the light off.
     */
    private double lightColor() {
        if (readyToShoot) return LIGHT_READY;
        if (turretManual) return LIGHT_MANUAL;
        if (limelight.isLost()) return LIGHT_NO_DATA;
        return section == Section.SEARCH ? LIGHT_SEARCHING : LIGHT_AIMING;
    }

    /** Shows lightColor(): READY at once (updateReady already confirmed it), other changes after LIGHT_SETTLE_SEC. */
    private void updateLight() {
        double color = lightColor();
        double now = getRuntime();
        if (color != lightWanted) {
            lightWanted = color;
            lightWantedSinceSec = now;
        }
        if (color == LIGHT_READY || now - lightWantedSinceSec >= LIGHT_SETTLE_SEC) setLight(color);
    }

    /** Sends a color to the RGB indicator light, if there is one (only when the color changes). */
    private void setLight(double color) {
        if (light != null && color != lightShowing) light.setPosition(color);
        lightShowing = color;
    }

    /** Sends servoPosition to the turret servo (only when it changes), never a bad number. */
    private void sendTurret() {
        if (!isFinite(servoPosition)) servoPosition = SERVO_START_POS;
        servoPosition = Range.clip(servoPosition, SERVO_MIN_POS, SERVO_MAX_POS);
        if (camServo != null && servoPosition != servoSent) {
            camServo.setPosition(servoPosition);
            servoSent = servoPosition;
        }
    }

    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    /** The light's color, or why there is no light, for the Driver Station. */
    private String lightText() {
        if (light == null) return "none (no Servo named \"" + LIGHT_NAME + "\" in the Robot Configuration)";
        return RgbIndicatorLight.name(lightShowing);
    }

    private boolean tagIsLost() {
        return tag == null && sinceTagSeen.seconds() > LOST_TIMEOUT_SEC;
    }

    // When the turret is pressed against an end of its travel, a tag up to this far past that end
    // still counts as centered; farther than this, the turret swings around for it. The servo's
    // deadband and gear slop blur the last degree or two, so a smaller number can send it back and forth.
    private static final double GO_AROUND_DEG = 2.0;

    // ...and it must stay that far past for this long (so shaking cannot send it around by mistake)
    private static final double GO_AROUND_SEC = 0.5;

    // Middle of the turret's travel, as a servo position
    private static final double MIDDLE_POS = (SERVO_MIN_POS + SERVO_MAX_POS) / 2;

    /**
     * How many degrees past an end of its travel the tag is, when the turret is pressed against that
     * end. 0 if the turret is not at an end, or the tag is not past it.
     */
    private double degreesPastTheEnd() {
        double change = steadyTx / SERVO_RANGE_DEG;
        double target = servoPosition + (HIGHER_POSITION_TURNS_RIGHT ? change : -change);
        if (servoPosition <= SERVO_MIN_POS && target < SERVO_MIN_POS) return (SERVO_MIN_POS - target) * SERVO_RANGE_DEG;
        if (servoPosition >= SERVO_MAX_POS && target > SERVO_MAX_POS) return (target - SERVO_MAX_POS) * SERVO_RANGE_DEG;
        return 0;
    }

    /**
     * True once the tag has stayed more than GO_AROUND_DEG past the end the turret is pressed against
     * for GO_AROUND_SEC, if the turret can reach the same direction the other way around (one full
     * turn away), which with 360 degrees of travel it always can.
     */
    private boolean shouldGoAround(double dt) {
        double past = degreesPastTheEnd();
        double travelDeg = (SERVO_MAX_POS - SERVO_MIN_POS) * SERVO_RANGE_DEG;
        if (past > GO_AROUND_DEG && 360.0 - past <= travelDeg) pastTheEndSec += dt;
        else pastTheEndSec = 0;
        return pastTheEndSec >= GO_AROUND_SEC;
    }

    /** Back to Section 1, sweeping to the other side of the travel, ignoring tags until the middle. */
    private void goAroundTheOtherWay() {
        searchTimer.reset();
        searchDirection = servoPosition <= SERVO_MIN_POS ? +1 : -1;
        goingAround = true;
        pastTheEndSec = 0;
        followedTagId = NO_TAG;
        clearFilter();
        section = Section.SEARCH;
    }

    private void clearFilter() {
        recentTx.clear();
        recentMedians.clear();
        lastFrameTime = Double.NaN;   // so the current camera frame can start the filter again
    }

    /** Back to Section 1, sweeping first toward the side where the tag was last seen. */
    private void goBackToSearch() {
        searchTimer.reset();
        boolean lastSeenOnRight = aimTx > 0;
        searchDirection = (lastSeenOnRight == HIGHER_POSITION_TURNS_RIGHT) ? +1 : -1;
        followedTagId = NO_TAG;
        goingAround = false;
        clearFilter();   // the next tag starts the filter fresh
        section = Section.SEARCH;
    }

    // =====================================================================================
    // ALLIANCE, ODOMETRY, TURRET BY HAND
    // =====================================================================================

    /** Red: tags 30-37, blue: tags 38-45 (the same rows as the autos). */
    private void setAlliance(boolean red) {
        redAlliance = red;
        tagRows = red ? TagLockAndAutoRpm.RED_TAG_ROWS : TagLockAndAutoRpm.BLUE_TAG_ROWS;
        int count = 0;
        for (int[] row : tagRows) count += row.length;
        targetTagIds = new int[count];
        int i = 0;
        for (int[] row : tagRows) for (int id : row) targetTagIds[i++] = id;
    }

    /** Starts the Pinpoint at the pose the auto saved, if it saved one recently. */
    private void initOdometry() {
        if (!PoseStorage.hasPose(POSE_MAX_AGE_SEC)) {
            odometryText = "none (no auto in the last 5 min): the turret sweeps to search";
            return;
        }
        try {
            Pose2d start = PoseStorage.pose;
            localizer = new PinpointLocalizer(hardwareMap, MecanumDrive.PARAMS.inPerTick, start);
            odometryText = String.format("from the auto, %.0f s ago (x %.0f, y %.0f in): searches toward the HIVE",
                    (System.currentTimeMillis() - PoseStorage.savedAtMs) / 1000.0, start.position.x, start.position.y);
        } catch (Throwable e) {
            localizer = null;
            odometryText = "OFF (no \"pinpoint\"?): the turret sweeps to search";
        }
    }

    private void updateOdometry() {
        if (localizer == null || getRuntime() - lastOdometryUpdateSec < 0.025) return;
        lastOdometryUpdateSec = getRuntime();
        try {
            localizer.update();
        } catch (Throwable e) {
            localizer = null;
            odometryText = "OFF (Pinpoint stopped answering)";
        }
    }

    /**
     * The servo position that points the camera at the alliance's HIVE by odometry (the closest one to
     * where the turret is, inside its travel), or NaN without a pose. Road Runner's heading is its
     * front (the motorFront end), which is this TeleOp's BACK.
     */
    private double odometryServoTarget() {
        if (localizer == null) return Double.NaN;
        Pose2d pose = localizer.getPose();
        double hiveX = redAlliance ? RED_HIVE_X : BLUE_HIVE_X;
        double hiveY = redAlliance ? RED_HIVE_Y : BLUE_HIVE_Y;
        double bearing = Math.atan2(hiveY - pose.position.y, hiveX - pose.position.x);
        double teleOpFront = pose.heading.toDouble() + Math.PI;
        double leftOfFrontDeg = Math.toDegrees(bearing - teleOpFront);       // + = to the left
        double leftDegPerPosition = HIGHER_POSITION_TURNS_RIGHT ? -SERVO_RANGE_DEG : SERVO_RANGE_DEG;
        double best = Double.NaN;
        for (int turns = -2; turns <= 2; turns++) {
            double position = SERVO_POS_FACING_FRONT + (leftOfFrontDeg + 360.0 * turns) / leftDegPerPosition;
            if (position < SERVO_MIN_POS || position > SERVO_MAX_POS) continue;
            if (Double.isNaN(best) || Math.abs(position - servoPosition) < Math.abs(best - servoPosition)) best = position;
        }
        return best;
    }

    private void moveTurretToward(double target, double degPerSec, double dt) {
        double maxStep = degPerSec * dt / SERVO_RANGE_DEG;
        servoPosition = Range.clip(servoPosition + Range.clip(target - servoPosition, -maxStep, maxStep),
                SERVO_MIN_POS, SERVO_MAX_POS);
    }

    /**
     * D-pad left/right (gamepad1) or the right stick (gamepad2) turn the turret by hand: turret MANUAL.
     * Y (gamepad1) or the right stick button (gamepad2): back to AUTO, searching from where it is.
     */
    private void updateTurretButtons(double dt) {
        double left = (gamepad1.dpad_left ? 1.0 : 0.0) - (gamepad1.dpad_right ? 1.0 : 0.0);
        double stick = -gamepad2.right_stick_x;
        if (Math.abs(stick) > STICK_DEADBAND) left += stick;
        left = Range.clip(left, -1.0, 1.0);

        if (gp1Y.pressed(gamepad1.y) | gp2Stick.pressed(gamepad2.right_stick_button)) {
            turretManual = false;
            followedTagId = NO_TAG;
            goingAround = false;
            searchingByOdometry = false;
            odometryLookHadData = false;
            clearFilter();
            searchTimer.reset();
            section = Section.SEARCH;
            return;
        }
        manualHoldSec = (left != 0.0) ? manualHoldSec + dt : 0.0;
        if (!turretManual && manualHoldSec >= MANUAL_ENTER_SEC) {
            turretManual = true;
            followedTagId = NO_TAG;   // any alliance tag in view still measures the distance
            section = Section.SEARCH;
        }
        if (turretManual) {
            double change = left * MANUAL_TURRET_DEG_PER_SEC * dt / SERVO_RANGE_DEG;
            servoPosition = Range.clip(servoPosition + (HIGHER_POSITION_TURNS_RIGHT ? -change : change),
                    SERVO_MIN_POS, SERVO_MAX_POS);
        }
    }

    /** The top line of the Driver Hub: READY, or what it is waiting for. */
    private String statusLine() {
        String rpm = String.format("%.0f/%.0f RPM", actualRpm, targetRpm)
                + (rpmTrim != 0.0 ? String.format(" (TRIM %+.0f, gamepad 2 X resets)", rpmTrim) : "");
        String limelightDown = limelight.isLost() ? " | LIMELIGHT DOWN: " + limelight.shortStatus() : "";
        if (readyToShoot) {
            return ">> READY TO SHOOT  " + rpm + (limelight.isLost() || turretManual ? " (aim by eye)" : "") + limelightDown;
        }
        if (motorMode == MotorMode.STOPPED) return ">> SPIN OFF: press LT" + limelightDown;
        if (Math.abs(actualRpm - targetRpm) > AT_SPEED_TOLERANCE_RPM) return ">> WAIT: spinning up " + rpm + limelightDown;
        if (section == Section.ALIGN) return ">> WAIT: turret aligning on the tags";
        return ">> WAIT: turret searching for tags " + idsText(targetTagIds, " or ");
    }

    // =====================================================================================
    // Telemetry (all parts)
    // =====================================================================================
    private void showTelemetry() {
        // The one line to look at
        telemetry.addLine(statusLine());
        if (spinOffSec >= SPIN_CHECK_SEC) telemetry.addLine(spinCheckText());
        telemetry.addData("Spin", "%s %.0f RPM (actual %.0f)%s%s", motorMode == MotorMode.STOPPED ? "OFF," : "target",
                motorMode == MotorMode.STOPPED ? 0.0 : targetRpm, actualRpm,
                presetRpm > 0.0 ? String.format(", PRESET %.0f", presetRpm) : ", auto",
                rpmTrim != 0.0 ? String.format(", TRIM %+.0f", rpmTrim) : "");
        telemetry.addData("Turret", "%s | %s", turretManual ? "MANUAL (Y = auto)" : "AUTO",
                camServo == null ? "NO \"" + CAM_SERVO_NAME + "\" IN THE ROBOT CONFIGURATION" : turretText());
        telemetry.addData("Alliance", "%s | Odometry: %s", redAlliance ? "RED" : "BLUE", odometryText);

        // DRIVE and INTAKE
        telemetry.addData("Drive", driveSpeedMult > 1.0 ? "FAST (B held)" : "normal");
        telemetry.addData("Gamepad 1", "left stick x %.2f y %.2f, right stick x %.2f (under %.2f counts as centered)",
                gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, DEADBAND);
        boolean braking = wheelPower[0] == 0 && wheelPower[1] == 0 && wheelPower[2] == 0 && wheelPower[3] == 0;
        telemetry.addData("Wheel power", "FL %.2f FR %.2f BL %.2f BR %.2f%s", wheelPower[0], wheelPower[1],
                wheelPower[2], wheelPower[3], braking ? " (0 sent: braking)" : "");
        telemetry.addData("Intake", intakePower < 0.0 ? "BACKWARDS (RB)" : intakePower > 0.0 ? "IN (RT)" : "off");
        telemetry.addData("Flippers", flipperText());

        // PART A: Limelight
        telemetry.addLine();
        telemetry.addData("Limelight", limelight.statusText());
        switch (section) {
            case SEARCH:
                telemetry.addData("Section", "1 - SEARCHING for AprilTag %s%s", idsText(targetTagIds, " or "),
                        turretManual ? " (turret by hand)" : searchingByOdometry ? " (by odometry toward the HIVE)"
                                : odometryMisses >= MAX_ODOMETRY_MISSES && localizer != null
                                ? " (sweeping: odometry aim found nothing twice, check SERVO_POS_FACING_FRONT)" : " (sweeping)");
                break;
            case ALIGN:
                telemetry.addData("Section", "2 - ALIGNING on %s", followedText());
                break;
            case LOCKED:
                telemetry.addData("Section", "3 - LOCKED on %s", followedText());
                break;
        }

        if (!limelightHasData) {
            telemetry.addData("tx", "waiting for Limelight data");
        } else if (tag == null) {
            telemetry.addData("tx", "tag not in view");
        } else {
            telemetry.addData("tx", "%s (this frame %.1f)", txText(steadyTx), aimTx);
            telemetry.addData("Aim", aimText());
        }
        telemetry.addData("Row check", rowCheck);
        telemetry.addData("Light", lightText());

        // PART B: Motor
        telemetry.addLine();
        if (rawDistanceIn > 0.0) {
            telemetry.addData("Floor distance", "%.1f in = %.0f cm (smoothed %.0f cm)", rawDistanceIn,
                    rawDistanceIn * ShooterRpmTable.CM_PER_INCH, smoothedDistanceIn * ShooterRpmTable.CM_PER_INCH);
            telemetry.addData("Measured with", distanceSource == ShooterRpmTable.DistanceSource.TAG_3D
                    ? "Limelight 3D data, " + (rowOf(tag.getFiducialId()) != null ? "to the middle of the row" : "to the tag")
                    : String.format("ty estimate (ty %.1f deg, no 3D data from Limelight), to the tag", lastTyDeg));
        } else if (noDataFromTag) {
            telemetry.addData("Floor distance", "CAN'T MEASURE: " + ShooterRpmTable.noDistanceHelp());
        } else if (haveDistance) {
            telemetry.addData("Floor distance", "tag not in view (last %.0f cm)", smoothedDistanceIn * ShooterRpmTable.CM_PER_INCH);
        } else {
            telemetry.addData("Floor distance", "no tag seen yet");
        }
        telemetry.addData("Auto RPM", rpmRuleText());

        switch (motorMode) {
            case WAITING_FOR_TAG: telemetry.addData("Motor", "DEFAULT %.0f RPM until the Limelight measures a distance", DEFAULT_RPM); break;
            case AUTO:            telemetry.addData("Motor", ShooterRpmTable.autoRpmForFloorDistance(smoothedDistanceIn) > MAX_RPM
                                          ? String.format("AUTO from distance (capped at %.0f RPM)", MAX_RPM) : "AUTO from distance"); break;
            case HOLDING:         telemetry.addData("Motor", "HOLDING the speed for the last distance measured"); break;
            case STOPPED:         telemetry.addData("Motor", "STOPPED (press LT to start)"); break;
        }
        telemetry.addData("Target RPM", "%.0f", motorMode == MotorMode.STOPPED ? 0.0 : targetRpm);
        telemetry.addData("Actual RPM", "%.0f", actualRpm);
        telemetry.addData("Spin control", spinPidfText);

        telemetry.addLine();
        for (String line : CONTROLS_TEXT) telemetry.addLine(line);

        telemetry.update();
    }

    /** Why the actual speed has stayed away from the target (see SPIN_CHECK_RPM), for the Driver Hub. */
    private String spinCheckText() {
        if (Math.abs(actualRpm) < 50.0) {
            return "!! SPIN MOTOR READS 0 RPM while it should spin: check spinMotor's encoder cable";
        }
        return String.format("!! SPIN %s: actual %.0f, target %.0f RPM for %.0f s. Check the motor type of \"%s\""
                        + " in the Robot Configuration (goBILDA 6000 RPM) and SPIN_PIDF in ShooterRpmTable",
                actualRpm > targetRpm ? "TOO FAST" : "TOO SLOW", actualRpm, targetRpm, spinOffSec, MOTOR_NAME);
    }

    /** How far the turret has turned from its start: "245 of 360 deg from start (servo 0.763)". */
    private String turretText() {
        double fromStart = Math.abs(servoPosition - SERVO_START_POS) * SERVO_RANGE_DEG;
        double travel = (SERVO_MAX_POS - SERVO_MIN_POS) * SERVO_RANGE_DEG;
        String end = servoPosition <= SERVO_MIN_POS ? ", at the start"
                : servoPosition >= SERVO_MAX_POS ? ", at the far end" : "";
        return String.format("%.0f of %.0f deg from start%s (servo %.3f)", fromStart, travel, end, servoPosition);
    }

    private static String txText(double txDegrees) {
        if (Math.abs(txDegrees) < 0.05) return "0.0 deg (centered)";
        return String.format("%.1f deg %s of center", Math.abs(txDegrees), txDegrees > 0 ? "right" : "left");
    }

    /** What Sections 2 and 3 aim at: "the middle of tags 30-33 (using tag 31)", or "AprilTag 37" */
    private String followedText() {
        int[] row = rowOf(followedTagId);
        if (row == null) return "AprilTag " + followedTagId;
        return String.format("the middle of tags %s (using tag %d)", idsText(row, " and "), followedTagId);
    }

    /** Where the turret aims this frame, and how the spot was found. */
    private String aimText() {
        int id = tag.getFiducialId();
        int[] row = rowOf(id);
        if (row == null) return String.format("tag %d itself (it is in no row in TAG_ROWS)", id);
        if (aimOffsetTagId != id) {
            return String.format("tag %d ITSELF: no 3D data from the Limelight, so it can't find the middle"
                    + " of the row (check the AprilTag pipeline's 3D settings)", id);
        }
        String text = String.format("middle of tags %s, %.1f deg %s of tag %d", idsText(row, " and "),
                Math.abs(aimOffsetDeg), aimOffsetDeg >= 0 ? "right" : "left", id);
        return aimOffsetFresh ? text : text + " (from an earlier frame: no 3D data in this one)";
    }

    /** Tag IDs for the Driver Station: "30-37" if they count up or down by 1, else "30, 32 or 35". */
    private static String idsText(int[] ids, String lastSeparator) {
        boolean countsByOne = ids.length >= 3;
        for (int i = 1; i < ids.length; i++) {
            int step = ids[i] - ids[i - 1];
            if (Math.abs(step) != 1 || step != ids[1] - ids[0]) countsByOne = false;
        }
        if (countsByOne) return ids[0] + "-" + ids[ids.length - 1];

        StringBuilder text = new StringBuilder();
        for (int i = 0; i < ids.length; i++) {
            if (i > 0) text.append(i == ids.length - 1 ? lastSeparator : ", ");
            text.append(ids[i]);
        }
        return text.toString();
    }
}
