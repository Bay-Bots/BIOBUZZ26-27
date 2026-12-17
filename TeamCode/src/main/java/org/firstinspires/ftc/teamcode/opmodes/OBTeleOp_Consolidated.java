// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/OBTeleOp_Consolidated.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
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
import org.firstinspires.ftc.teamcode.opmodes.Flippers.Flip;

import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.List;

/*
 * OB TeleOp Consolidated
 * The mecanum drive, the Limelight tag lock with auto RPM, and the two-motor intake, together in
 * one TeleOp. Everything is on gamepad1.
 *
 * BUTTONS (gamepad1)
 *   Left stick            drive and strafe
 *   Right stick           turn
 *   B (hold)              fast mode (it was on X: X is emptyFlower now)
 *   X (press)             emptyFlower: flippers down, back up, slam into the flower, run the intake,
 *                         flippers back up. Press X again to stop it early. See EMPTY FLOWER below.
 *   Right trigger (RT)    hold: run the intake
 *   Right bumper (RB)     hold: run the intake backwards (wins if RT is held too)
 *   Left trigger (LT)     press: start the motor spin
 *   Left bumper (LB)      press: stop the motor spin (it coasts down)
 *   The camera turret needs no buttons: it finds the tags and aims at them by itself.
 *
 * DRIVE - the drive from "OB TeleOp + Shooter (Velocity)", copied here unchanged: RobotStructure's
 *   motor setup and driveFromGamepad(), and the fast mode from that TeleOp's loop (held on B here,
 *   because X runs emptyFlower). The only thing left out is RobotStructure looking up the trap
 *   servos ("servoTrapLeft" and "servoTrapRight"), which this TeleOp does not use. Because it is a
 *   copy, changing RobotStructure later does not change this TeleOp.
 *
 * PART A - LIMELIGHT TAG LOCK - from "Limelight Tag Lock + Auto RPM" (LimelightTagLockAutoRpm
 *   explains how it works and how to tune it), with two additions:
 *   - It looks for AprilTags 30-33 as well as 34-37.
 *   - Tags 30-33 and 34-37 are two separate rows of 4 tags side by side. Whichever tag of a row
 *     the turret follows, it aims at the middle of the row (halfway between the row's 2nd and 3rd
 *     tags), not at the tag itself. See TAG_ROWS and TAG_SPACING_IN.
 *   From Play, the turret searches until it sees a tag, turns to aim at the middle of that tag's
 *   row, and stays locked on. The RGB light shows red while searching, yellow while turning to
 *   aim, green when locked, and is off while the Limelight is not sending data.
 *
 * PART B - AUTO RPM FROM TAG DISTANCE - the same as "Limelight Tag Lock + Auto RPM", except:
 *   - The buttons: the motor does not spin until you press LT, and LB stops it.
 *   - The distance is measured to the middle of the tag's row, where the turret aims.
 *   While it spins, its speed comes from the DISTANCE -> RPM table: DEFAULT_RPM until the camera
 *   has measured a distance, then the RPM for that distance. When the tag is out of view, it keeps
 *   the speed for the last distance measured.
 *
 * INTAKE - two motors that always get the same power: RT runs them, RB runs them backwards.
 *
 * EMPTY FLOWER (X) - the auto's emptyFlower(), on a button. It pushes the same way as the auto: into
 *   the flower with the end that faces it in the auto (the motorFront end), which is the robot's
 *   BACK in this TeleOp. So back up to the flower, let go of the sticks, and press X:
 *     1. Both flippers go DOWN.
 *     2. It moves a little away from the flower (TeleOp forward) for BACK_UP_SEC.
 *     3. It slams backward into the flower at SLAM_POWER (full) for SLAM_SEC.
 *     4. The sticks drive again, and the intake runs for FLOWER_INTAKE_SEC (RB still runs it
 *        backwards).
 *     5. Both flippers go back UP.
 *   It drives by itself only in steps 2 and 3 (under a second). Press X again at any step to stop:
 *   the flippers go UP and the intake goes back to RT and RB. The turret and the motor spin keep
 *   going the whole time. The flipper positions are in Flippers.java, shared with the auto.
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
 *   - the flipper positions in Flippers.java (the auto uses the same ones), and BACK_UP_SEC below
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

    private static final String BUTTONS_TEXT = "RT intake | RB intake backwards | LT start spin | LB stop spin"
            + " | X emptyFlower | B fast";

    // =========================
    // DRIVE (copied from RobotStructure, unchanged)
    // =========================
    // --- Tunables ---
    private static final double DEADBAND = 0.05;  // stick deadzone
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
    // EMPTY FLOWER (X) - the auto's emptyFlower(). The flipper settings are in Flippers.java,
    // shared with the auto. The rest are the auto's numbers, except the back-up is timed here.
    // =========================
    private static final double BACK_UP_POWER = 0.4;       // drive power while backing up, as in the auto
    // How long it backs up before the slam. The auto backs up 3 in, measured with the Pinpoint; this
    // TeleOp has no Pinpoint, so it goes by time. 0.25 s at 0.4 power is roughly 3 in: tune it on the
    // robot (higher = farther back = a harder slam).
    private static final double BACK_UP_SEC = 0.25;
    private static final double SLAM_POWER = 1.0;          // drive power for the slam (1 = full), as in the auto
    private static final double SLAM_SEC = 0.5;            // how long the slam drives, as in the auto
    private static final double FLOWER_INTAKE_SEC = 5.0;   // how long the intake runs after the slam, as in the auto

    // =========================
    // PART A: AprilTag
    // (PART A's settings started as a copy of the ones in LimelightTagLockAutoRpm. Changing them
    // there does not change this TeleOp.)
    // =========================
    private static final int PIPELINE_INDEX = 0;              // Limelight pipeline set up for AprilTags
    private static final int LIMELIGHT_POLL_HZ = 50;          // results asked for per second (SDK default 100)
    private static final int[] TARGET_TAG_IDS = { 30, 31, 32, 33, 34, 35, 36, 37 };   // the tags this program looks for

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
    private static final int[][] TAG_ROWS = {
            { 30, 31, 32, 33 },
            { 34, 35, 36, 37 },
    };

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

    // A result older than this means the Limelight has stopped sending data
    private static final long MAX_RESULT_AGE_MS = 250;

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
    private static final double LIGHT_NO_DATA   = RgbIndicatorLight.OFF;     // Limelight not sending data
    private static final double LIGHT_SEARCHING = RgbIndicatorLight.RED;     // Section 1: looking for a tag
    private static final double LIGHT_ALIGNING  = RgbIndicatorLight.YELLOW;  // Section 2: centering on the tag
    private static final double LIGHT_LOCKED    = RgbIndicatorLight.GREEN;   // Section 3: locked on the tag

    private static final int NO_TAG = -1;

    // =========================
    // PART B: Motor
    // =========================
    // goBILDA 6000 RPM Yellow Jacket: 28 encoder ticks per output shaft revolution (1:1 gearbox)
    private static final double TICKS_PER_REV = 28.0;

    private static final double MAX_RPM = 6000.0;

    // Speed used if LT starts the motor before the camera has measured a distance to a tag
    private static final double DEFAULT_RPM = 2500.0;

    // =========================
    // PART B: Built-in DISTANCE -> RPM table, a copy of the one in LimelightTagLockAutoRpm.
    // THE RPM NUMBERS ARE PLACEHOLDERS. It is only used if there is no table saved on the Robot
    // Controller (/sdcard/FIRST/settings/shooter_rpm_table.csv, see ShooterRpmTable). Changing the
    // table in LimelightTagLockAutoRpm does not change this one.
    // =========================
    // Floor distance to the tag, in inches (closest first). Each distance pairs with the RPM
    // directly below it. Closer than the first row uses the first RPM; farther than the last
    // row uses the last RPM. You can add or remove rows, as long as both lists stay the same
    // length.
    private static final double[] TABLE_DISTANCE_IN = {   24,   36,   48,   60,   72,   96,  120,  144,  168 };
    private static final double[] TABLE_RPM         = { 2500, 2800, 3100, 3400, 3700, 4300, 4900, 5500, 6000 };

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

    // EMPTY FLOWER
    private Flippers flippers;                        // the two flipper servos (see Flippers.java)

    // PART A and PART B
    private Limelight3A limelight;
    private Servo camServo;
    private Servo light;                              // RGB indicator light, or null if not configured
    private DcMotorEx motor;

    // =========================
    // DRIVE and INTAKE state (for the Driver Station)
    // =========================
    private double driveSpeedMult = 0.8;              // the drive's speedMult on the last loop
    private double intakePower = 0.0;                 // the power the intake motors were last given

    // =========================
    // EMPTY FLOWER state
    // =========================
    private enum FlowerStep { OFF, BACKING_UP, SLAMMING, INTAKE }

    private FlowerStep flowerStep = FlowerStep.OFF;
    private final ElapsedTime flowerTimer = new ElapsedTime();   // time since the current step started
    private boolean prevFlowerButton = false;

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

    private double lightShowing = RgbIndicatorLight.OFF;   // the color last sent to the light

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

    private ShooterRpmTable table;           // the DISTANCE -> RPM table in use
    private boolean tableFromFile = false;   // true: loaded from the file saved on the Robot Controller

    @Override
    public void runOpMode() {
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

        // EMPTY FLOWER. The flippers go UP here, like in the auto. If they aren't in the Robot
        // Configuration, the TeleOp still runs, and X skips them.
        flippers = new Flippers(hardwareMap);
        flippers.setFlip(Flip.UP);

        // PART A and PART B (the same as Limelight Tag Lock + Auto RPM)
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        camServo = hardwareMap.get(Servo.class, CAM_SERVO_NAME);
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);

        // Motor setup. FLOAT so it coasts to a stop instead of slamming the brakes at high RPM.
        motor.setDirection(MOTOR_DIRECTION);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0.0);

        // A servo cannot report where it is, so send it to a known position to start from
        camServo.setPosition(servoPosition);

        // The light is optional: tryGet returns null, instead of stopping with an error, if there
        // is no "rgbLight" in the Robot Configuration. It stays off until Play.
        light = hardwareMap.tryGet(Servo.class, LIGHT_NAME);
        setLight(RgbIndicatorLight.OFF);

        // Use the table saved on the Robot Controller if there is one, else the built-in one
        ShooterRpmTable saved = ShooterRpmTable.loadOrNull();
        tableFromFile = saved != null;
        table = tableFromFile ? saved : new ShooterRpmTable(TABLE_DISTANCE_IN, TABLE_RPM);

        // How often telemetry goes to the Driver Station over Wi-Fi. It was 11 ms (about 90 times a
        // second), which keeps the Wi-Fi link busy the whole run. 50 ms (20 times a second) is still
        // smooth to read and is much lighter on the Control Hub's Wi-Fi.
        telemetry.setMsTransmissionInterval(50);

        // The Limelight takes a while to boot, so keep asking until it switches pipelines
        while (opModeInInit() && !limelight.pipelineSwitch(PIPELINE_INDEX)) {
            telemetry.addData("Status", "Waiting for the Limelight to respond");
            telemetry.update();
            sleep(500);
        }

        // How often the SDK asks the Limelight for a new result over USB. The SDK's default is 100 times
        // a second, each one a new connection over the Limelight's USB cable. 50 is lighter on the
        // Control Hub's USB and processor, and the turret still gets a new result every 20 ms.
        limelight.setPollRateHz(LIMELIGHT_POLL_HZ);

        // Without start(), getLatestResult() always returns null
        limelight.start();

        telemetry.addData("Status", "Ready. Press Play to drive. LT starts the motor spin.");
        telemetry.addData("Light", lightText());
        telemetry.addData("Table", tableText());
        if (!flippers.bothConfigured()) {
            telemetry.addLine("!! \"flipperLeft\" and \"flipperRight\" must both be in the Robot");
            telemetry.addLine("!! Configuration. X (emptyFlower) skips the missing ones.");
        }
        telemetry.addLine(BUTTONS_TEXT);
        telemetry.update();

        waitForStart();
        loopTimer.reset();

        // The motor spin stays off until LT is pressed. Don't count an LT that was already held
        // when Play was pressed.
        motorMode = MotorMode.STOPPED;
        prevSpinStart = spinStartHeld();
        // The same for X: emptyFlower starts only on a new press after Play
        prevFlowerButton = flowerButtonHeld();

        while (opModeIsActive()) {
            // Seconds since the last loop, so servo speeds do not depend on how fast the loop runs
            double dt = Math.min(loopTimer.seconds(), MAX_LOOP_SEC);
            loopTimer.reset();

            // EMPTY FLOWER (X starts it, X again stops it)
            updateEmptyFlower();

            // DRIVE, except while emptyFlower drives by itself (backing up and slamming)
            if (!flowerIsDriving()) updateDrive();

            // PART A: Limelight tag lock
            lookForTag();

            switch (section) {
                case SEARCH: section1Search(dt); break;
                case ALIGN:  section2Align(dt);  break;
                case LOCKED: section3Locked(dt); break;
            }

            camServo.setPosition(servoPosition);
            setLight(lightColor());

            // PART B: Motor speed from tag distance (LT starts it, LB stops it)
            updateMotor();

            // INTAKE (RT runs it, RB runs it backwards, emptyFlower runs it after the slam)
            updateIntake();

            showTelemetry();
        }

        setDriverPowerZERO();
        setIntakePower(0.0);
        motor.setPower(0.0);
        setLight(RgbIndicatorLight.OFF);
        limelight.stop();
    }

    // =====================================================================================
    // BUTTONS (all of them except the sticks)
    // =====================================================================================
    private boolean intakeInHeld()  { return gamepad1.right_trigger > TRIGGER_PRESSED; }  // RT
    private boolean intakeOutHeld() { return gamepad1.right_bumper; }                     // RB
    private boolean spinStartHeld() { return gamepad1.left_trigger > TRIGGER_PRESSED; }   // LT
    private boolean spinStopHeld()  { return gamepad1.left_bumper; }                      // LB
    private boolean fastHeld()      { return gamepad1.b; }                                // B (hold)
    private boolean flowerButtonHeld() { return gamepad1.x; }                             // X (press)

    // =====================================================================================
    // DRIVE - copied from RobotStructure and OB TeleOp + Shooter, unchanged except that fast mode
    // is on B (X runs emptyFlower)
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

        // IMPORTANT: map computed wheel powers to the correct motors.
        // setDriverMotorPower(frontRight, frontLeft, backRight, backLeft)
        setDriverMotorPower(fr / max, fl / max, br / max, bl / max);
    }

    private static double applyDeadband(double v, double d) {
        return (Math.abs(v) < d) ? 0.0 : v;
    }

    /** expo = sign(x)*|x|^p; p>=1.0 */
    private static double expo(double v, double p) {
        double s = Math.signum(v);
        return s * Math.pow(Math.abs(v), p);
    }

    // =====================================================================================
    // INTAKE - RT runs it, RB runs it backwards. RB wins if both are held, so a stuck game piece
    // can be pushed back out without letting go of RT first. emptyFlower (X) also runs it after
    // the slam; RB still wins then.
    // =====================================================================================
    private void updateIntake() {
        if (intakeOutHeld()) {
            setIntakePower(-INTAKE_REVERSE_POWER);
        } else if (intakeInHeld() || flowerStep == FlowerStep.INTAKE) {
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
    // EMPTY FLOWER (X) - the auto's emptyFlower(), run a little each loop so the TeleOp never
    // stops: the turret keeps aiming and the motor spin keeps going.
    //   X: flippers DOWN -> BACKING_UP (BACK_UP_SEC) -> SLAMMING (SLAM_SEC)
    //      -> INTAKE (FLOWER_INTAKE_SEC, the sticks drive again) -> flippers UP -> OFF
    //   X again at any step: flippers UP -> OFF
    // =====================================================================================
    private void updateEmptyFlower() {
        // X starts it, or stops it if it is running. Only a new press counts, not holding X.
        boolean button = flowerButtonHeld();
        if (button && !prevFlowerButton) {
            if (flowerStep == FlowerStep.OFF) {
                flippers.setFlip(Flip.DOWN);
                startFlowerStep(FlowerStep.BACKING_UP);
            } else {
                stopEmptyFlower();
            }
        }
        prevFlowerButton = button;

        // On to the next step once this one's time is up
        double stepSec = flowerTimer.seconds();
        if (flowerStep == FlowerStep.BACKING_UP && stepSec >= BACK_UP_SEC) {
            startFlowerStep(FlowerStep.SLAMMING);
        } else if (flowerStep == FlowerStep.SLAMMING && stepSec >= SLAM_SEC) {
            startFlowerStep(FlowerStep.INTAKE);   // the sticks drive again from this loop on
        } else if (flowerStep == FlowerStep.INTAKE && stepSec >= FLOWER_INTAKE_SEC) {
            stopEmptyFlower();
        }

        // While it backs up and slams it drives by itself (the loop skips updateDrive()). TeleOp
        // forward (+y) is the auto's back-up direction, away from the flower; backward is the slam.
        if (flowerStep == FlowerStep.BACKING_UP) {
            driveCartesian(0.0, BACK_UP_POWER, 0.0);
        } else if (flowerStep == FlowerStep.SLAMMING) {
            driveCartesian(0.0, -SLAM_POWER, 0.0);
        }
    }

    /** True while emptyFlower drives the robot by itself (backing up and slamming). */
    private boolean flowerIsDriving() {
        return flowerStep == FlowerStep.BACKING_UP || flowerStep == FlowerStep.SLAMMING;
    }

    private void startFlowerStep(FlowerStep step) {
        flowerStep = step;
        flowerTimer.reset();
    }

    /** Ends emptyFlower: flippers UP, and the drive and the intake go back to the buttons. */
    private void stopEmptyFlower() {
        flowerStep = FlowerStep.OFF;
        flippers.setFlip(Flip.UP);
    }

    /** What emptyFlower is doing, for the Driver Station. */
    private String flowerText() {
        String text;
        switch (flowerStep) {
            case BACKING_UP: text = "backing up (X stops it)"; break;
            case SLAMMING:   text = "SLAMMING into the flower (X stops it)"; break;
            case INTAKE:     text = String.format("intake, %.1f s left (X stops it)",
                                     Math.max(0.0, FLOWER_INTAKE_SEC - flowerTimer.seconds())); break;
            default:         text = "ready (press X)"; break;
        }
        text += ", flippers " + flippers.getFlip();
        if (!flippers.bothConfigured()) text += " (!! a flipper is missing from the Robot Configuration)";
        return text;
    }

    // =====================================================================================
    // PART B - AUTO RPM FROM TAG DISTANCE
    // LT starts the motor, LB stops it. While it runs, the speed comes from the
    // DISTANCE -> RPM table.
    // =====================================================================================
    private void updateMotor() {
        // Measure the distance every loop (even while stopped) so the Driver Station shows it,
        // and so the motor starts at the right speed when LT is pressed
        measureDistance();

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
            if (haveDistance) {
                // Speed from the table. With no distance this loop (tag out of view), this is the
                // speed for the last distance measured, so the motor keeps its speed.
                targetRpm = Range.clip(table.rpmFor(smoothedDistanceIn), 0.0, MAX_RPM);
                motorMode = (rawDistanceIn > 0.0) ? MotorMode.AUTO : MotorMode.HOLDING;
            } else {
                // No distance measured yet since Play
                motorMode = MotorMode.WAITING_FOR_TAG;
                targetRpm = DEFAULT_RPM;
            }
        }

        if (motorMode == MotorMode.STOPPED) {
            // Cut power (coast) rather than commanding 0 velocity, which would actively brake
            motor.setPower(0.0);
        } else {
            motor.setVelocity(rpmToTicksPerSec(targetRpm));
        }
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

        if (distance < MIN_VALID_DISTANCE_IN || distance > MAX_VALID_DISTANCE_IN) {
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

    private String tableText() {
        String range = String.format("%.0f-%.0f in", table.distanceAt(0), table.distanceAt(table.size() - 1));
        return tableFromFile
                ? String.format("saved on the Robot Controller (%d points, %s)", table.size(), range)
                : "built-in PLACEHOLDER table, " + range;
    }

    /**
     * Why the speed is what it is. Past either end of the table the RPM does not change any
     * more, so say so: that is what it looks like when the motor seems "stuck".
     */
    private String autoText() {
        double first = table.distanceAt(0);
        double last = table.distanceAt(table.size() - 1);
        if (smoothedDistanceIn > last) {
            return String.format("AUTO - PAST the farthest table point (%.0f in), so it uses that point's %.0f RPM",
                    last, table.rpmAt(table.size() - 1));
        }
        if (smoothedDistanceIn < first) {
            return String.format("AUTO - CLOSER than the nearest table point (%.0f in), so it uses that point's %.0f RPM",
                    first, table.rpmAt(0));
        }
        return "AUTO from distance";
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
            followedTagId = tag.getFiducialId();
            onTargetSec = 0;
            pastTheEndSec = 0;
            section = Section.ALIGN;
            return;
        }

        // No camera data: wait here instead of sweeping past a tag the camera cannot report
        if (!limelightHasData) return;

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
        LLResult result = limelight.getLatestResult();
        limelightHasData = result != null && result.getStaleness() <= MAX_RESULT_AGE_MS;

        List<LLResultTypes.FiducialResult> tagsInView = limelightHasData ? result.getFiducialResults() : null;
        tag = findTag(tagsInView);
        if (tag == null) return;

        // Sections 2 and 3 may switch to another tag of the same row: it aims at the same spot
        if (section != Section.SEARCH) followedTagId = tag.getFiducialId();

        aimTx = tag.getTargetXDegrees() + aimOffsetFor(tag);
        sinceTagSeen.reset();
        checkRow(tagsInView);

        // The SDK reads the Limelight more often than the camera takes pictures, so the same frame
        // can come back several times. Add each camera frame to the vibration filter only once.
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
        for (int targetId : TARGET_TAG_IDS) {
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
        aimOffsetFresh = camera != null;
        if (camera != null) {
            aimOffsetDeg = degreesToRowMiddle(camera, inchesToRowMiddle(id), tag.getTargetYDegrees());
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
    private static double inchesToRowMiddle(int tagId) {
        int[] row = rowOf(tagId);
        if (row == null) return 0.0;
        int place = placeInRow(row, tagId);
        double toMiddle = ((row.length - 1) / 2.0 - place) * TAG_SPACING_IN;
        // The end tags: END_TAG_TO_MIDDLE_IN, toward the middle
        if (place == 0 || place == row.length - 1) toMiddle = Math.signum(toMiddle) * END_TAG_TO_MIDDLE_IN;
        return toMiddle;
    }

    /** The row in TAG_ROWS that a tag is in, or null if it is in none. */
    private static int[] rowOf(int tagId) {
        for (int[] row : TAG_ROWS) {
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
    private static boolean inSameRow(int tagA, int tagB) {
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
                orderRight ? "order OK" : "ORDER IS BACKWARDS (reverse this row in TAG_ROWS)");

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
        double degreesRight = TRACK_GAIN * txDegrees * dt;
        double positionChange = degreesRight / SERVO_RANGE_DEG;
        if (!HIGHER_POSITION_TURNS_RIGHT) positionChange = -positionChange;

        servoPosition = Range.clip(servoPosition + positionChange, SERVO_MIN_POS, SERVO_MAX_POS);
    }

    /** The light's color for what the camera is doing right now (see the LIGHT_ settings). */
    private double lightColor() {
        if (!limelightHasData) return LIGHT_NO_DATA;
        switch (section) {
            case ALIGN:  return LIGHT_ALIGNING;
            case LOCKED: return LIGHT_LOCKED;
            default:     return LIGHT_SEARCHING;
        }
    }

    /** Sends a color to the RGB indicator light, if there is one. */
    private void setLight(double color) {
        lightShowing = color;
        if (light != null) light.setPosition(color);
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
        boolean lastSeenOnRight = aimTx > 0;
        searchDirection = (lastSeenOnRight == HIGHER_POSITION_TURNS_RIGHT) ? +1 : -1;
        followedTagId = NO_TAG;
        goingAround = false;
        clearFilter();   // the next tag starts the filter fresh
        section = Section.SEARCH;
    }

    // =====================================================================================
    // Telemetry (all parts)
    // =====================================================================================
    private void showTelemetry() {
        // DRIVE and INTAKE
        telemetry.addData("Drive", flowerIsDriving() ? "emptyFlower is driving"
                : driveSpeedMult > 1.0 ? "FAST (B held)" : "normal");
        telemetry.addData("Intake", intakePower < 0.0 ? "BACKWARDS (RB)"
                : intakePower > 0.0 ? (intakeInHeld() ? "IN (RT)" : "IN (emptyFlower)") : "off");
        telemetry.addData("emptyFlower", flowerText());

        // PART A: Limelight
        telemetry.addLine();
        switch (section) {
            case SEARCH:
                telemetry.addData("Section", "1 - SEARCHING for AprilTag %s", idsText(TARGET_TAG_IDS, " or "));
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

        telemetry.addData("Turret", turretText());
        telemetry.addData("Light", lightText());

        // PART B: Motor
        double actualRpm = ticksPerSecToRpm(motor.getVelocity());

        telemetry.addLine();
        if (rawDistanceIn > 0.0) {
            telemetry.addData("Floor distance", "%.1f in (smoothed %.1f in)", rawDistanceIn, smoothedDistanceIn);
            telemetry.addData("Measured with", distanceSource == ShooterRpmTable.DistanceSource.TAG_3D
                    ? "Limelight 3D data, " + (rowOf(tag.getFiducialId()) != null ? "to the middle of the row" : "to the tag")
                    : String.format("ty estimate (ty %.1f deg, no 3D data from Limelight), to the tag", lastTyDeg));
        } else if (noDataFromTag) {
            telemetry.addData("Floor distance", "CAN'T MEASURE: " + ShooterRpmTable.noDistanceHelp());
        } else if (haveDistance) {
            telemetry.addData("Floor distance", "tag not in view (last %.1f in)", smoothedDistanceIn);
        } else {
            telemetry.addData("Floor distance", "no tag seen yet");
        }
        telemetry.addData("Table", tableText());

        switch (motorMode) {
            case WAITING_FOR_TAG: telemetry.addData("Motor", "DEFAULT %.0f RPM until a tag is seen", DEFAULT_RPM); break;
            case AUTO:            telemetry.addData("Motor", autoText()); break;
            case HOLDING:         telemetry.addData("Motor", "HOLDING the speed for the last distance measured"); break;
            case STOPPED:         telemetry.addData("Motor", "STOPPED (press LT to start)"); break;
        }
        telemetry.addData("Target RPM", "%.0f", motorMode == MotorMode.STOPPED ? 0.0 : targetRpm);
        telemetry.addData("Actual RPM", "%.0f", actualRpm);

        telemetry.addLine();
        telemetry.addLine(BUTTONS_TEXT);

        telemetry.update();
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
