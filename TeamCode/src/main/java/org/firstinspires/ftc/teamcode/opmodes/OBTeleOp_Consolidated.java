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
 *   X (hold)              fast mode
 *   Right trigger (RT)    hold: run the intake
 *   Right bumper (RB)     hold: run the intake backwards (wins if RT is held too)
 *   Left trigger (LT)     press: start the motor spin
 *   Left bumper (LB)      press: stop the motor spin (it coasts down)
 *   The camera turret needs no buttons: it finds the tag and stays on it by itself.
 *
 * DRIVE - the drive from "OB TeleOp + Shooter (Velocity)", copied here unchanged: RobotStructure's
 *   motor setup and driveFromGamepad(), and the X fast mode from that TeleOp's loop. The only
 *   thing left out is RobotStructure looking up the trap servos ("servoTrapLeft" and
 *   "servoTrapRight"), which this TeleOp does not use. Because it is a copy, changing
 *   RobotStructure later does not change this TeleOp.
 *
 * PART A - LIMELIGHT TAG LOCK - copied unchanged from "Limelight Tag Lock + Auto RPM"
 *   (LimelightTagLockAutoRpm explains how it works and how to tune it). From Play, the turret
 *   looks for AprilTag 34, 35, 36 or 37, centers the camera on it, and stays locked on.
 *   The RGB light shows red while searching, yellow while centering, green when locked, and is
 *   off while the Limelight is not sending data.
 *
 * PART B - AUTO RPM FROM TAG DISTANCE - the same as "Limelight Tag Lock + Auto RPM", except for
 *   the buttons: the motor does not spin until you press LT, and LB stops it. While it spins,
 *   its speed comes from the DISTANCE -> RPM table: DEFAULT_RPM until the camera has measured
 *   the distance to a tag, then the RPM for that distance. When the tag is out of view, it keeps
 *   the speed for the last distance measured.
 *
 * INTAKE - two motors that always get the same power: RT runs them, RB runs them backwards.
 *
 * Robot Configuration:
 *   - Drive motors                                 "motorFrontRight", "motorFrontLeft",
 *                                                  "motorBackRight", "motorBackLeft"
 *   - Limelight 3A                                 "limelight"
 *   - goBILDA 5-turn servo that turns the turret   "camServo"
 *   - goBILDA 6000 RPM motor (the motor spin)      "spinMotor"
 *   - goBILDA RGB Indicator Light (optional)       "rgbLight"
 *   - The two intake motors                        "intakeLeft", "intakeRight"
 *
 * Before the first run, check the intake motor directions (INTAKE_LEFT_DIRECTION and
 * INTAKE_RIGHT_DIRECTION below).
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
    // Buttons (the intake and motor spin buttons are read in intakeInHeld() and the methods
    // after it, so that is the place to change them)
    // =========================
    // A trigger counts as pressed once it is pushed in past this far (0 = let go, 1 = all the way)
    private static final double TRIGGER_PRESSED = 0.5;

    private static final String BUTTONS_TEXT = "RT intake | RB intake backwards | LT start spin | LB stop spin | X fast";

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
    // PART A: AprilTag
    // (PART A's settings are a copy of the ones in LimelightTagLockAutoRpm. Changing them there
    // does not change this TeleOp.)
    // =========================
    private static final int PIPELINE_INDEX = 0;              // Limelight pipeline set up for AprilTags
    private static final int[] TARGET_TAG_IDS = { 34, 35, 36, 37 };   // the tags this program looks for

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
    // PART A state
    // =========================
    private enum Section { SEARCH, ALIGN, LOCKED }

    private Section section = Section.SEARCH;
    private double servoPosition = SERVO_START_POS;   // where the servo is being told to go
    private int searchDirection = +1;                 // +1: servo position going up, -1: going down
    private boolean goingAround = false;              // swinging around to the far side for a tag
    private double pastTheEndSec = 0;                 // how long the tag has stayed past an end of travel
    private int followedTagId = NO_TAG;               // the tag (34-37) Sections 2 and 3 follow

    // What the camera sees on this loop
    private boolean limelightHasData;
    private LLResultTypes.FiducialResult tag;         // the target tag, or null if it is not in view
    private double lastTx;                            // tx the last time the tag was in view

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

        // Send telemetry often so the Driver Station keeps up with the camera
        telemetry.setMsTransmissionInterval(11);

        // The Limelight takes a while to boot, so keep asking until it switches pipelines
        while (opModeInInit() && !limelight.pipelineSwitch(PIPELINE_INDEX)) {
            telemetry.addData("Status", "Waiting for the Limelight to respond");
            telemetry.update();
            sleep(500);
        }

        // Without start(), getLatestResult() always returns null
        limelight.start();

        telemetry.addData("Status", "Ready. Press Play to drive. LT starts the motor spin.");
        telemetry.addData("Light", lightText());
        telemetry.addData("Table", tableText());
        telemetry.addLine(BUTTONS_TEXT);
        telemetry.update();

        waitForStart();
        loopTimer.reset();

        // The motor spin stays off until LT is pressed. Don't count an LT that was already held
        // when Play was pressed.
        motorMode = MotorMode.STOPPED;
        prevSpinStart = spinStartHeld();

        while (opModeIsActive()) {
            // Seconds since the last loop, so servo speeds do not depend on how fast the loop runs
            double dt = Math.min(loopTimer.seconds(), MAX_LOOP_SEC);
            loopTimer.reset();

            // DRIVE
            updateDrive();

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

            // INTAKE (RT runs it, RB runs it backwards)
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
    // BUTTONS for the intake and the motor spin
    // =====================================================================================
    private boolean intakeInHeld()  { return gamepad1.right_trigger > TRIGGER_PRESSED; }  // RT
    private boolean intakeOutHeld() { return gamepad1.right_bumper; }                     // RB
    private boolean spinStartHeld() { return gamepad1.left_trigger > TRIGGER_PRESSED; }   // LT
    private boolean spinStopHeld()  { return gamepad1.left_bumper; }                      // LB

    // =====================================================================================
    // DRIVE - copied from RobotStructure and OB TeleOp + Shooter, unchanged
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

    /** The drive code from OB TeleOp + Shooter's loop(), unchanged: hold X for fast mode. */
    private void updateDrive() {
        boolean squaredInputs = true;
        double speedMult = 0.8;
        if (gamepad1.x) {
            speedMult = 1.5;
            if (!gamepad1.x) {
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
     * Reads the floor distance to the tag being tracked, in inches, into rawDistanceIn (0 if
     * there is no good reading this loop), and updates the smoothed distance the RPM is based
     * on. Uses ShooterRpmTable's measurement, the same one LimelightTagLockAutoRpm uses.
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
    // The servo slowly sweeps the camera until it sees AprilTag 34, 35, 36 or 37.
    // =====================================================================================
    private void section1Search(double dt) {
        // While swinging around to the far side for a tag (see goAroundTheOtherWay), ignore tags
        // until the turret is past the middle of its travel
        if (goingAround && (searchDirection > 0 ? servoPosition >= MIDDLE_POS : servoPosition <= MIDDLE_POS)) {
            goingAround = false;
        }
        if (tag != null && goingAround) clearFilter();
        else if (tag != null) {
            // Found one. Remember which, so Sections 2 and 3 stay on this tag.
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
    // The servo constantly adjusts its position to make tx = zero degrees.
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
        turnToward(tag.getTargetXDegrees(), dt);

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
        if (Math.abs(steadyTx) > ON_TARGET_DEG) turnToward(tag.getTargetXDegrees(), dt);
    }

    // =====================================================================================
    // PART A - shared by the sections
    // =====================================================================================

    /** Reads the newest Limelight result and picks out the tag the current section wants. */
    private void lookForTag() {
        LLResult result = limelight.getLatestResult();
        limelightHasData = result != null && result.getStaleness() <= MAX_RESULT_AGE_MS;

        tag = limelightHasData ? findTag(result.getFiducialResults()) : null;
        if (tag == null) return;

        lastTx = tag.getTargetXDegrees();
        sinceTagSeen.reset();

        // The SDK reads the Limelight more often than the camera takes pictures, so the same frame
        // can come back several times. Add each camera frame to the vibration filter only once.
        // (A timestamp of 0 means the Limelight did not send one: then every reading counts.)
        double frameTime = result.getTimestamp();
        if (frameTime == 0 || frameTime != lastFrameTime) addToFilter(lastTx);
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

    /** The wanted tag, or null. If more than one is in view, the biggest (closest) one. */
    private LLResultTypes.FiducialResult findTag(List<LLResultTypes.FiducialResult> tags) {
        if (tags == null) return null;

        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult candidate : tags) {
            if (!isWanted(candidate.getFiducialId())) continue;
            if (best == null || candidate.getTargetArea() > best.getTargetArea()) best = candidate;
        }
        return best;
    }

    /**
     * Section 1 wants tag 34, 35, 36 or 37. Sections 2 and 3 want only the tag they are following,
     * so the camera does not jump between tags when more than one is in view.
     */
    private boolean isWanted(int tagId) {
        if (section != Section.SEARCH) return tagId == followedTagId;

        for (int targetId : TARGET_TAG_IDS) {
            if (tagId == targetId) return true;
        }
        return false;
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
        boolean lastSeenOnRight = lastTx > 0;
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
        telemetry.addData("Drive", driveSpeedMult > 1.0 ? "FAST (X held)" : "normal");
        telemetry.addData("Intake", intakePower > 0.0 ? "IN (RT)" : intakePower < 0.0 ? "BACKWARDS (RB)" : "off");

        // PART A: Limelight
        telemetry.addLine();
        switch (section) {
            case SEARCH:
                telemetry.addData("Section", "1 - SEARCHING for AprilTag %s", targetIdsText());
                break;
            case ALIGN:
                telemetry.addData("Section", "2 - ALIGNING on AprilTag %d", followedTagId);
                break;
            case LOCKED:
                telemetry.addData("Section", "3 - LOCKED on AprilTag %d", followedTagId);
                break;
        }

        if (!limelightHasData) {
            telemetry.addData("tx", "waiting for Limelight data");
        } else if (tag == null) {
            telemetry.addData("tx", "tag not in view");
        } else {
            telemetry.addData("tx", "%s (this frame %.1f)", txText(steadyTx), tag.getTargetXDegrees());
        }

        telemetry.addData("Turret", turretText());
        telemetry.addData("Light", lightText());

        // PART B: Motor
        double actualRpm = ticksPerSecToRpm(motor.getVelocity());

        telemetry.addLine();
        if (rawDistanceIn > 0.0) {
            telemetry.addData("Floor distance", "%.1f in (smoothed %.1f in)", rawDistanceIn, smoothedDistanceIn);
            telemetry.addData("Measured with", distanceSource == ShooterRpmTable.DistanceSource.TAG_3D
                    ? "Limelight 3D data"
                    : String.format("ty estimate (ty %.1f deg, no 3D data from Limelight)", lastTyDeg));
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

    /** "34, 35, 36 or 37" */
    private static String targetIdsText() {
        StringBuilder ids = new StringBuilder();
        for (int i = 0; i < TARGET_TAG_IDS.length; i++) {
            if (i > 0) ids.append(i == TARGET_TAG_IDS.length - 1 ? " or " : ", ");
            ids.append(TARGET_TAG_IDS[i]);
        }
        return ids.toString();
    }
}
