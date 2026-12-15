// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/TagLockAndAutoRpm.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.internal.usb.EthernetOverUsbSerialNumber;

import java.net.InetAddress;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * The camera turret's tag lock (PART A) and the spin motor's auto RPM (PART B). This is THE ONE COPY:
 * every program that uses the turret runs this code, so they all aim and pick the speed the same way:
 *   - OB TeleOp Consolidated
 *   - the autos: redAllianceAndWeAreBetterTeamSoYeah and RR Example Auto (they run it on every loop,
 *     from START to the end, exactly like the TeleOp)
 *   - the test TeleOps: Limelight Tag Lock + Auto RPM, and Limelight Tag Lock + RPM Step Up
 * Change a setting here and it changes in all of them.
 *
 * PART A - LIMELIGHT TAG LOCK (no buttons)
 *   The Limelight 3A is on a turret that a servo turns left and right. It finds AprilTags 30-37, turns to
 *   aim at the middle of the Cell above the row of tags it sees, and stays locked on. It runs in three
 *   sections, and the Driver Hub shows which one is running:
 *     SECTION 1 - SEARCH   The turret sweeps back and forth across its whole travel until it sees a tag.
 *     SECTION 2 - ALIGN    The turret turns until the aim spot is in the middle of the camera's view.
 *     SECTION 3 - LOCKED   Locked on. If the robot or the tags move, the turret follows.
 *   If the tags stay out of sight for LOST_TIMEOUT_SEC, it goes back to Section 1 and sweeps toward the
 *   side where they were last seen. The RGB light: red = searching, yellow = aligning, green = locked,
 *   off = the Limelight is not sending data.
 *
 * WHERE IT AIMS: tags 30-33 and 34-37 are two rows of 4 tags. The turret aims at the middle of the Cell
 *   opening, where the official BIOBUZZ field (the FTC SDK's AprilTag library) puts each row's aim spot:
 *   between the middle two tags, AIM_BEHIND_TAGS_IN behind the tags. Every tag of the row in view gives
 *   its own estimate of that spot from the Limelight's 3D data, and the turret uses the middle one.
 *   AIM_TRIM_IN moves the spot sideways if the shots still land to one side.
 *
 * TURRET TRAVEL: at INIT the turret goes to TURRET_START_DEG = 180 degrees of the big turret gear from
 *   servo position 0, and from there it turns up to TURRET_TRAVEL_EACH_WAY_DEG = 180 degrees to each
 *   side: servo 0.000 to 0.652. That covers every direction, so it can always reach the tags.
 *
 * PART B - AUTO RPM FROM TAG DISTANCE (goBILDA 6000 RPM motor)
 *   spinOn() (holding LT in the TeleOp) starts the motor. Its speed comes from the DISTANCE -> RPM table for the
 *   floor distance to the middle of the row: DEFAULT_RPM until a distance has been measured, then the
 *   table's RPM. With the tags out of view, it keeps the speed for the last distance measured.
 *   spinAt(rpm) runs it at a fixed speed instead (RPM Step Up), and spinOff() stops it (it coasts down).
 *   readyToShoot() is true while the turret is locked on AND the motor is up to speed: the autos only
 *   feed balls into the motor then.
 *
 * THE LIMELIGHT CONNECTION (see the "Limelight connection" settings): nothing here ever waits for the
 *   Limelight. If it stops sending data (a loose USB cable, a reboot), the turret holds still, the light
 *   goes off and the Driver Hub says so. When the data comes back, everything picks up again by itself,
 *   and the Limelight is switched back to the AprilTag pipeline if it rebooted. There is no need to scan
 *   the Robot Configuration again: if "limelight" is missing from it, this code reaches the Limelight at
 *   LIMELIGHT_IP anyway.
 *
 * Robot Configuration: Limelight 3A "limelight" (see LIMELIGHT_IP), the turret servo "camServo" (goBILDA
 * 5-turn servo, in servo mode), the spin motor "spinMotor", and the optional RGB light "rgbLight".
 *
 * HOW A PROGRAM USES IT
 *   aim = new TagLockAndAutoRpm(hardwareMap);   // INIT: the turret goes to its start, the Limelight starts
 *   while (opModeInInit()) { aim.readCameraOnly(); show aim.limelightStatus() and aim.tagIdsInView() }
 *   waitForStart();
 *   while (opModeIsActive()) { aim.update(); ... aim.addTelemetry(telemetry); telemetry.update(); }
 *   aim.stop();
 *   An auto calls update(heading) instead of update(), with the robot's heading from Road Runner.
 */
public class TagLockAndAutoRpm {

    // =========================
    // Hardware names (must match the Robot Configuration)
    // =========================
    private static final String LIMELIGHT_NAME = "limelight";
    private static final String CAM_SERVO_NAME = "camServo";
    private static final String MOTOR_NAME     = "spinMotor";
    private static final String LIGHT_NAME     = "rgbLight";

    // =========================
    // Limelight connection
    // =========================
    // The Limelight pipeline set up for AprilTags (family 36h11). A helper running in the background
    // switches the Limelight to it, and switches it back whenever the Limelight reports another pipeline
    // (after the Limelight reboots, for example). Nothing waits for it.
    private static final int PIPELINE_INDEX = 0;

    // The Limelight's address on its USB connection. The SDK talks to the Limelight at this address; the
    // "serial number" on the configuration screen is only a label. If the Robot Configuration has no
    // "limelight" (or it was lost), this code talks to the Limelight at this address anyway, so the
    // program still works without scanning it in again. 172.29.0.1 is the Limelight 3A's address unless
    // its "USB ID" setting was changed (USB ID n -> 172.29.n.1).
    private static final String LIMELIGHT_IP = "172.29.0.1";

    // A result older than this means the Limelight has stopped sending data
    private static final long MAX_RESULT_AGE_MS = 250;

    // How often the background helper checks the Limelight's pipeline
    private static final long PIPELINE_CHECK_MS = 500;

    // The helper stops by itself once the program hasn't used this class for this long (it ended)
    private static final long HELPER_IDLE_STOP_MS = 3000;

    // =========================
    // PART A: the tags and the aim spot
    // =========================
    // The tags this program looks for
    private static final int[] TARGET_TAG_IDS = { 30, 31, 32, 33, 34, 35, 36, 37 };

    // Each row's tag ids from LEFT to RIGHT, as seen when you face the tags. On the official BIOBUZZ
    // field the lowest id of each row is on the left. With two tags of a row in view, the Driver Hub's
    // "Row check" line says whether the order is right.
    private static final int[][] TAG_ROWS = {
            { 30, 31, 32, 33 },
            { 34, 35, 36, 37 },
    };

    // Where the center of each tag of a row is, in inches to the RIGHT of the middle of the Cell opening
    // (as seen when you face the tags), for the 1st, 2nd, 3rd and 4th tag of each row in TAG_ROWS. The
    // official BIOBUZZ numbers (FTC SDK AprilTag library): the tags are NOT evenly spaced. The middle
    // two are 5.5" apart and the outer two 13" apart. The "Row check" line measures them.
    private static final double[] TAG_X_IN_ROW_IN = { -6.5, -2.75, 2.75, 6.5 };

    // How far BEHIND the tags (into the field element) the middle of the Cell opening is, in inches
    // (official BIOBUZZ number). From off to one side, a spot behind the tags is a few degrees away from
    // the middle of the tags, so aiming at the middle of the tags aimed beside the Cell.
    private static final double AIM_BEHIND_TAGS_IN = 5.622;

    // Moves the aim spot sideways, in inches: + moves it to the RIGHT, - to the left, as seen when you
    // face the tags. 0 = the middle of the Cell opening. If the shots still land to one side of the Cell,
    // set this to how far they miss by, the other way (shots 2" to the left: AIM_TRIM_IN = 2.0).
    private static final double AIM_TRIM_IN = 0.0;

    // Which way the Limelight's 3D data counts sideways. Limelight's documentation says its X points to
    // the right of the tag, as seen when you face the tag: true. Only change this if the "Row check"
    // line says "3D SIDEWAYS IS BACKWARDS".
    private static final boolean TAG_X_POINTS_RIGHT = true;

    // =========================
    // PART A: the turret (camera servo)
    // =========================
    // Degrees the TURRET (the big 176-tooth gear) turns when the servo goes from position 0.0 to 1.0.
    // The servo is a goBILDA 2000 Series 5-Turn Dual Mode Servo in servo mode: it turns 0.9 degrees per
    // microsecond of pulse, so the SDK's default 600-2400 us range turns it 1620 degrees (4.5 turns). Its
    // 60-tooth gear drives the 176-tooth turret gear: 1620 * 60 / 176 = about 552 degrees of turret.
    private static final double SERVO_RANGE_DEG = 1620.0 * 60.0 / 176.0;

    // Where the turret starts at INIT (in every program), and the middle of its travel: this many
    // degrees of TURRET (the big gear, not the servo) from servo position 0. 180 = servo position 0.326.
    private static final double TURRET_START_DEG = 180.0;

    // How far the turret may turn to EACH side of its start, in degrees of turret. 180 = half a turn
    // left and half a turn right, so it can point in any direction. The search sweeps all of it, back
    // and forth. Lower it if the Limelight's cable gets pulled tight.
    private static final double TURRET_TRAVEL_EACH_WAY_DEG = 180.0;

    // The servo positions, worked out from the settings above (start 0.326, travel 0.000 to 0.652)
    private static final double SERVO_START_POS = TURRET_START_DEG / SERVO_RANGE_DEG;
    private static final double SERVO_MIN_POS = Math.max(0.0, SERVO_START_POS - TURRET_TRAVEL_EACH_WAY_DEG / SERVO_RANGE_DEG);
    private static final double SERVO_MAX_POS = Math.min(1.0, SERVO_START_POS + TURRET_TRAVEL_EACH_WAY_DEG / SERVO_RANGE_DEG);

    // true: a higher servo position turns the camera to the right (seen from behind the camera).
    // false on the turret, because the servo gear and the turret gear turn opposite ways. If the camera
    // turns AWAY from the tag in Section 2 (it flips between Sections 1 and 2), flip it.
    private static final boolean HIGHER_POSITION_TURNS_RIGHT = false;

    // Which way the turret turns first when it starts searching: true = to the left
    private static final boolean FIRST_SEARCH_TURNS_LEFT = true;

    // =========================
    // PART A, Section 1: search
    // =========================
    // Turret sweep speed. At 60, a sweep from one end of the travel to the other (360 degrees) takes 6 s.
    // Slower = less motion blur: lower it if the camera sweeps past a tag without seeing it.
    private static final double SEARCH_SPEED_DEG_PER_SEC = 60.0;

    // =========================
    // PART A, Sections 2 and 3: align and stay locked
    // =========================
    // How hard the servo chases the aim spot: turn speed (deg/sec) = TRACK_GAIN * tx (deg). Higher
    // follows a moving target more closely. Too high and the camera swings back and forth across it.
    private static final double TRACK_GAIN = 5.0;

    // tx this close to zero counts as zero. A servo cannot hold exactly 0.00 degrees. If the servo
    // twitches while locked, or Section 2 never hands over to Section 3, raise this to 1.0: the 5-turn
    // servo's smallest step is about 1.2 degrees of turret (its 4 us deadband).
    private static final double ON_TARGET_DEG = 0.5;

    // Section 2 hands over to Section 3 once the steady tx has stayed at zero for this long
    private static final double LOCK_CONFIRM_SEC = 0.25;

    // Tags out of sight this long: give up and go back to Section 1. Shorter gaps (blur, something
    // passing in front of the tags) just make the servo wait where it is.
    private static final double LOST_TIMEOUT_SEC = 0.5;

    // Vibration filter. The motors shake the camera, so tx jumps around from frame to frame. The
    // decisions "is it centered?" (Section 2 locks) and "has it moved?" (Section 3 follows) use a steady
    // tx: the median of the last TX_FILTER_FRAMES frames, averaged over the last TX_AVERAGE_SEC. The
    // turret still turns by each frame's tx, so it follows a moving target as quickly as before.
    private static final int TX_FILTER_FRAMES = 3;
    private static final double TX_AVERAGE_SEC = 0.25;

    // Longest time step used for one loop, so one slow loop cannot throw the servo a long way
    private static final double MAX_LOOP_SEC = 0.1;

    // When the turret is pressed against an end of its travel, a target up to this far past that end
    // still counts as centered; farther than this, the turret swings around for it the other way
    private static final double GO_AROUND_DEG = 2.0;
    // ...and it must stay that far past for this long (so shaking cannot send it around by mistake)
    private static final double GO_AROUND_SEC = 0.5;
    // Middle of the turret's travel, as a servo position
    private static final double MIDDLE_POS = (SERVO_MIN_POS + SERVO_MAX_POS) / 2;

    // =========================
    // PART A: RGB indicator light, the color for each section (any color from RgbIndicatorLight)
    // =========================
    private static final double LIGHT_NO_DATA   = RgbIndicatorLight.OFF;     // Limelight not sending data
    private static final double LIGHT_SEARCHING = RgbIndicatorLight.RED;     // Section 1: looking for a tag
    private static final double LIGHT_ALIGNING  = RgbIndicatorLight.YELLOW;  // Section 2: turning to aim
    private static final double LIGHT_LOCKED    = RgbIndicatorLight.GREEN;   // Section 3: locked on

    private static final int NO_TAG = -1;

    // =========================
    // PART B: motor
    // =========================
    // goBILDA 6000 RPM Yellow Jacket: 28 encoder ticks per output shaft revolution (1:1 gearbox)
    private static final double TICKS_PER_REV = 28.0;
    private static final double MAX_RPM = 6000.0;
    // Speed used before the camera has measured a distance
    private static final double DEFAULT_RPM = 2500.0;
    // Flip to REVERSE if the motor spins the wrong way
    private static final DcMotorSimple.Direction MOTOR_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // "Up to speed": the actual RPM is this close to the target
    private static final double AT_SPEED_TOLERANCE_RPM = 100.0;

    // If the motor can't reach the target (a table RPM higher than it can spin), it counts as up to
    // speed once it stops getting faster: it has been spinning for LEVELED_OFF_MIN_SEC, it is at least
    // LEVELED_OFF_MIN_FRACTION of the target, and its RPM (and the target) have stayed within
    // LEVELED_OFF_RPM for LEVELED_OFF_SEC.
    private static final double LEVELED_OFF_MIN_SEC = 1.5;
    private static final double LEVELED_OFF_SEC = 0.5;
    private static final double LEVELED_OFF_RPM = 75.0;
    private static final double LEVELED_OFF_MIN_FRACTION = 0.85;

    // Each shot slows the motor down a little. Once feeding has started, readyToShoot() stays true until
    // the RPM is more than this far below the target; then it waits for the motor to get back up to speed.
    private static final double FEED_PAUSE_RPM = 300.0;

    // =========================
    // PART B: Built-in DISTANCE -> RPM table. THE RPM NUMBERS ARE PLACEHOLDERS. It is only used if there
    // is no table saved on the Robot Controller (/sdcard/FIRST/settings/shooter_rpm_table.csv, see
    // ShooterRpmTable). Find the real RPMs with "Limelight Tag Lock + RPM Step Up".
    // =========================
    // Floor distance to the middle of the row, in inches (closest first), and the RPM for each. Closer
    // than the first row uses the first RPM; farther than the last row uses the last RPM. You can add or
    // remove rows, as long as both lists stay the same length.
    private static final double[] TABLE_DISTANCE_IN = {   24,   36,   48,   60,   72,   96,  120,  144,  168 };
    private static final double[] TABLE_RPM         = { 2500, 2800, 3100, 3400, 3700, 4300, 4900, 5500, 6000 };

    // Smooths out jitter in the distance reading so the motor speed does not wobble.
    // 1.0 = no smoothing (follows every reading), smaller = smoother but slower to react.
    private static final double DISTANCE_SMOOTHING = 0.3;

    // Readings outside this range are treated as bad data and ignored
    private static final double MIN_VALID_DISTANCE_IN = 2.0;
    private static final double MAX_VALID_DISTANCE_IN = 400.0;

    // =========================
    // Hardware
    // =========================
    // Made once, the first time a program runs without "limelight" in the Robot Configuration
    private static Limelight3A limelightWithoutConfig;

    private final Limelight3A limelight;
    private final boolean limelightInConfig;          // false: reached at LIMELIGHT_IP without the configuration
    private final Servo camServo;
    private final Servo light;                        // RGB indicator light, or null if not configured
    private final DcMotorEx motor;

    // =========================
    // Limelight connection state
    // =========================
    private Thread pipelineHelper;
    private volatile boolean helperStopped = false;
    private volatile long lastUsedMs = System.currentTimeMillis();
    private volatile boolean pipelineOk = false;      // the Limelight reports PIPELINE_INDEX

    private long lastDataMs = 0;                      // when the last fresh result came (0 = none yet)
    private int dropouts = 0;                         // how many times the data stopped coming
    private double longestDropoutSec = 0;

    // =========================
    // PART A state
    // =========================
    private enum Section { SEARCH, ALIGN, LOCKED }

    private Section section = Section.SEARCH;
    private double servoPosition = SERVO_START_POS;   // where the servo is being told to go
    // +1: servo position going up, -1: going down
    private int searchDirection = (FIRST_SEARCH_TURNS_LEFT != HIGHER_POSITION_TURNS_RIGHT) ? +1 : -1;
    private boolean goingAround = false;              // swinging around to the far side for a tag
    private double pastTheEndSec = 0;                 // how long the target has stayed past an end of travel
    private int followedTagId = NO_TAG;               // the tag Sections 2 and 3 follow. It can change to
                                                      // another tag of the same row (same aim spot).

    // What the camera sees on this loop
    private boolean limelightHasData;
    private List<LLResultTypes.FiducialResult> tagsInView;   // every tag in view, or null
    private LLResultTypes.FiducialResult tag;         // the tag the section wants, or null if none in view
    private double aimTx;                             // tx of the aim spot, the last time a tag was in view

    // The aim spot (see TAG_ROWS)
    private int aimTagCount = 0;                      // tags whose 3D data gave the aim spot this frame
    private double aimOffsetDeg = 0.0;                // how far right of the followed tag the spot is
    private int aimOffsetTagId = NO_TAG;              // the tag aimOffsetDeg was worked out for
    private String rowCheck = "needs 2 tags of one row in view";   // the last "Row check" result

    private double lightShowing = RgbIndicatorLight.OFF;   // the color last sent to the light

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime sinceTagSeen = new ElapsedTime();
    private final ElapsedTime sinceTargetSeen = new ElapsedTime();   // any tag in TARGET_TAG_IDS
    private boolean targetEverSeen = false;
    private double lastHeadingRad = Double.NaN;       // robot heading on the last update(heading)
    private boolean started = false;                  // false until the first update()
    private double onTargetSec = 0;                   // how long the steady tx has stayed at zero

    // Vibration filter (see TX_FILTER_FRAMES and TX_AVERAGE_SEC)
    private final ArrayDeque<Double> recentTx = new ArrayDeque<>();
    private final ArrayDeque<double[]> recentMedians = new ArrayDeque<>();
    private double steadyTx;
    private double lastFrameTime = Double.NaN;
    private final ElapsedTime clock = new ElapsedTime();

    // =========================
    // PART B state
    // =========================
    private enum MotorMode { WAITING_FOR_TAG, AUTO, HOLDING, MANUAL, STOPPED }

    private MotorMode motorMode = MotorMode.STOPPED;
    private double targetRpm = DEFAULT_RPM;
    private double manualRpm = DEFAULT_RPM;           // the speed for spinAt()
    private double actualRpm = 0.0;                   // read once per update()

    private boolean haveDistance = false;    // true once a good distance has been measured
    private double smoothedDistanceIn = 0.0; // filtered distance the RPM is based on
    private double rawDistanceIn = 0.0;      // this loop's reading (0 if none)
    private boolean noDataFromTag = false;   // tag in view but no usable distance from it
    private ShooterRpmTable.DistanceSource distanceSource = ShooterRpmTable.DistanceSource.NONE;
    private int distanceTagCount = 0;        // tags the distance was measured with this loop
    private double lastTyDeg = 0.0;

    // Up to speed and ready to shoot (see AT_SPEED_TOLERANCE_RPM and FEED_PAUSE_RPM)
    private final ElapsedTime spinTimer = new ElapsedTime();     // time since the motor started
    private final ElapsedTime steadyTimer = new ElapsedTime();   // time the RPM has stayed steady
    private double steadyRpm = 0.0, steadyTargetRpm = 0.0;
    private boolean upToSpeed = false;
    private boolean leveledOff = false;
    private boolean readyToShoot = false;
    private double feedReferenceRpm = 0.0;

    private final ShooterRpmTable table;
    private final boolean tableFromFile;

    /**
     * INIT: the turret goes to its start position (TURRET_START_DEG), the motor and the light are off,
     * and the Limelight starts sending data. Nothing here waits for the Limelight.
     */
    public TagLockAndAutoRpm(HardwareMap hardwareMap) {
        Limelight3A configured = hardwareMap.tryGet(Limelight3A.class, LIMELIGHT_NAME);
        limelightInConfig = configured != null;
        limelight = limelightInConfig ? configured : limelightWithoutConfig();

        camServo = hardwareMap.get(Servo.class, CAM_SERVO_NAME);
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);

        // FLOAT so it coasts to a stop instead of slamming the brakes at high RPM
        motor.setDirection(MOTOR_DIRECTION);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0.0);

        // A servo cannot report where it is, so send it to a known position to start from
        camServo.setPosition(servoPosition);

        // The light is optional: tryGet returns null, instead of stopping with an error, if there is no
        // "rgbLight" in the Robot Configuration. It stays off until START.
        light = hardwareMap.tryGet(Servo.class, LIGHT_NAME);
        setLight(RgbIndicatorLight.OFF);

        // Use the table saved on the Robot Controller if there is one, else the built-in one
        ShooterRpmTable saved = ShooterRpmTable.loadOrNull();
        tableFromFile = saved != null;
        table = tableFromFile ? saved : new ShooterRpmTable(TABLE_DISTANCE_IN, TABLE_RPM);

        // Start reading the Limelight right away. Without start(), it never sends any data. This does not
        // wait: if the Limelight is still booting or unplugged, the data simply starts when it's ready.
        limelight.start();
        keepPipelineHelperRunning();
    }

    // =====================================================================================
    // What the programs call
    // =====================================================================================

    /**
     * Before START: reads which tags the camera sees (for tagIdsInView() and limelightStatus()). It doesn't
     * move anything: the turret starts moving on the first update(), at START.
     */
    public void readCameraOnly() {
        keepPipelineHelperRunning();
        LLResult result = readLimelight();
        tagsInView = limelightHasData ? result.getFiducialResults() : null;
        noteTargetsInView();
    }

    /**
     * For an auto: one pass of the TeleOp's loop (update()), on every loop from START on, with the robot's
     * heading from Road Runner (radians).
     *
     * The robot turns much faster in an auto (up to 180 degrees a second) than a driver turns it, too
     * fast for the camera alone to follow. So first the turret turns back by however much the robot
     * turned since the last loop, which keeps it pointing the same way on the field. Then the TeleOp's
     * tag lock corrects what's left.
     */
    public void update(double robotHeadingRad) {
        if (!Double.isNaN(lastHeadingRad)) {
            double turnedLeftDeg = Math.toDegrees(Math.atan2(Math.sin(robotHeadingRad - lastHeadingRad),
                    Math.cos(robotHeadingRad - lastHeadingRad)));
            // The robot turned left, so the turret turns right by the same amount (and the other way round)
            double positionChange = turnedLeftDeg / SERVO_RANGE_DEG;
            if (!HIGHER_POSITION_TURNS_RIGHT) positionChange = -positionChange;
            servoPosition = Range.clip(servoPosition + positionChange, SERVO_MIN_POS, SERVO_MAX_POS);
        }
        lastHeadingRad = robotHeadingRad;
        update();
    }

    /**
     * One pass of the tag lock (PART A) and the motor speed (PART B): reads the Limelight, aims the
     * turret, sets the light and sets the spin motor's speed. Call it on every loop from START on.
     */
    public void update() {
        keepPipelineHelperRunning();
        if (!started) {
            started = true;
            loopTimer.reset();
        }
        // Seconds since the last loop, so servo speeds do not depend on how fast the loop runs
        double dt = Math.min(loopTimer.seconds(), MAX_LOOP_SEC);
        loopTimer.reset();

        // PART A: Limelight tag lock
        lookForTag();
        switch (section) {
            case SEARCH: section1Search(dt); break;
            case ALIGN:  section2Align(dt);  break;
            case LOCKED: section3Locked(dt); break;
        }
        camServo.setPosition(servoPosition);
        setLight(lightColor());

        // PART B: Motor speed from tag distance
        updateMotor();
    }

    /** Starts the spin motor (holding LT in the TeleOp). Its speed comes from the table from the next update() on. */
    public void spinOn() {
        if (motorMode == MotorMode.STOPPED || motorMode == MotorMode.MANUAL) motorMode = MotorMode.WAITING_FOR_TAG;
    }

    /** Runs the spin motor at a fixed speed instead of the table's (for RPM Step Up). */
    public void spinAt(double rpm) {
        manualRpm = Range.clip(rpm, 0.0, MAX_RPM);
        motorMode = MotorMode.MANUAL;
    }

    /** Stops the spin motor (letting go of LT in the TeleOp). It coasts down. */
    public void spinOff() {
        motorMode = MotorMode.STOPPED;
        motor.setPower(0.0);
        upToSpeed = false;
        readyToShoot = false;
    }

    /** True while the spin motor is running and up to speed (see AT_SPEED_TOLERANCE_RPM). */
    public boolean spinAtSpeed() {
        return motorMode != MotorMode.STOPPED && upToSpeed;
    }

    /** True while the turret is locked on (Section 3, the light is green). */
    public boolean isLocked() {
        return section == Section.LOCKED;
    }

    /**
     * True while it's OK to feed balls into the spin motor: the turret is locked on AND the motor is up to
     * speed. Once true, it stays true through the small slowdown each shot causes (FEED_PAUSE_RPM), and
     * goes false if the lock is lost or the motor slows down more than that.
     */
    public boolean readyToShoot() {
        return motorMode != MotorMode.STOPPED && section == Section.LOCKED && readyToShoot;
    }

    /** True if the Limelight sent fresh data on the last update() or readCameraOnly(). */
    public boolean hasLimelightData() {
        return limelightHasData;
    }

    /** The ids of every AprilTag the camera saw on the last update() or readCameraOnly(). */
    public List<Integer> tagIdsInView() {
        List<Integer> ids = new ArrayList<>();
        if (tagsInView == null) return ids;
        for (LLResultTypes.FiducialResult t : tagsInView) ids.add(t.getFiducialId());
        return ids;
    }

    /** Seconds since the camera last saw any of the tags in TARGET_TAG_IDS (infinite if it never has). */
    public double secondsSinceTargetSeen() {
        return targetEverSeen ? sinceTargetSeen.seconds() : Double.POSITIVE_INFINITY;
    }

    /** At the end: stops the motor, turns off the light and stops the Limelight and its helper. */
    public void stop() {
        helperStopped = true;
        spinOff();
        setLight(RgbIndicatorLight.OFF);
        limelight.stop();
    }

    /** Is the Limelight sending data, for the Driver Hub. */
    public String limelightStatus() {
        String where = limelightInConfig ? ""
                : " [no \"" + LIMELIGHT_NAME + "\" in the Robot Configuration: using " + LIMELIGHT_IP + "]";
        if (limelightHasData) {
            String text = pipelineOk ? "OK" : "OK, switching it to pipeline " + PIPELINE_INDEX;
            if (dropouts > 0) {
                text += String.format(" (its data stopped %d time%s, longest %.1f s)",
                        dropouts, dropouts == 1 ? "" : "s", longestDropoutSec);
            }
            return text + where;
        }
        if (lastDataMs == 0) {
            return "NO DATA YET. It takes a while to boot after the robot is turned on. If this stays, check"
                    + " its USB cable" + where;
        }
        return String.format("NO DATA for %.0f s. Check its USB cable and power. It picks up again by itself"
                        + " when the Limelight is back: DON'T scan the Robot Configuration again%s",
                (System.currentTimeMillis() - lastDataMs) / 1000.0, where);
    }

    /** Which DISTANCE -> RPM table is in use, for the Driver Hub. */
    public String tableText() {
        String range = String.format("%.0f-%.0f in", table.distanceAt(0), table.distanceAt(table.size() - 1));
        return tableFromFile
                ? String.format("saved on the Robot Controller (%d points, %s)", table.size(), range)
                : "built-in PLACEHOLDER table, " + range + " (find the real RPMs with Limelight Tag Lock + RPM Step Up)";
    }

    /**
     * Adds what the Limelight, the turret and the spin motor are doing to the Driver Hub (call
     * telemetry.update() after).
     */
    public void addTelemetry(Telemetry telemetry) {
        // PART A: Limelight and turret
        telemetry.addData("Limelight", limelightStatus());
        switch (section) {
            case SEARCH: telemetry.addData("Turret", "1 - SEARCHING for AprilTag %s", idsText(TARGET_TAG_IDS, " or ")); break;
            case ALIGN:  telemetry.addData("Turret", "2 - ALIGNING on %s", followedText()); break;
            case LOCKED: telemetry.addData("Turret", "3 - LOCKED on %s", followedText()); break;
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
        telemetry.addData("Turret position", turretText());
        telemetry.addData("Light", light == null
                ? "none (no Servo named \"" + LIGHT_NAME + "\" in the Robot Configuration)"
                : RgbIndicatorLight.name(lightShowing));

        // PART B: distance and motor
        telemetry.addLine();
        if (rawDistanceIn > 0.0) {
            telemetry.addData("Floor distance", "%.1f in (smoothed %.1f in)", rawDistanceIn, smoothedDistanceIn);
            telemetry.addData("Measured with", distanceSource == ShooterRpmTable.DistanceSource.TAG_3D
                    ? String.format("Limelight 3D data from %d tag%s, to the middle of the row",
                            distanceTagCount, distanceTagCount == 1 ? "" : "s")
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
            case MANUAL:          telemetry.addData("Motor", "SET BY HAND"); break;
            case STOPPED:         telemetry.addData("Motor", "STOPPED"); break;
        }
        telemetry.addData("Target RPM", "%.0f", motorMode == MotorMode.STOPPED ? 0.0 : targetRpm);
        telemetry.addData("Actual RPM", "%.0f%s", actualRpm, motorMode == MotorMode.STOPPED ? ""
                : upToSpeed ? (leveledOff ? " (as fast as it goes: counts as up to speed)" : " (up to speed)") : " (speeding up)");
        telemetry.addData("Ready to shoot", readyToShootText());
    }

    // =====================================================================================
    // Limelight connection
    // =====================================================================================

    /** The Limelight at LIMELIGHT_IP, for when the Robot Configuration has no "limelight". */
    private static synchronized Limelight3A limelightWithoutConfig() {
        if (limelightWithoutConfig == null) {
            try {
                limelightWithoutConfig = new Limelight3A(
                        EthernetOverUsbSerialNumber.fromIpAddress(LIMELIGHT_IP, "teamcode"),
                        LIMELIGHT_NAME, InetAddress.getByName(LIMELIGHT_IP));
            } catch (java.net.UnknownHostException e) {
                // Only happens if LIMELIGHT_IP is not written as four numbers
                throw new IllegalArgumentException("LIMELIGHT_IP is not an IP address: " + LIMELIGHT_IP, e);
            }
        }
        return limelightWithoutConfig;
    }

    /** Reads the newest Limelight result, and keeps track of whether the data is coming. */
    private LLResult readLimelight() {
        LLResult result = limelight.getLatestResult();
        boolean fresh = result != null && result.getStaleness() <= MAX_RESULT_AGE_MS;
        long now = System.currentTimeMillis();
        if (fresh) {
            if (!limelightHasData && lastDataMs != 0) {
                // The data came back after stopping
                longestDropoutSec = Math.max(longestDropoutSec, (now - lastDataMs) / 1000.0);
            }
            lastDataMs = now;
        } else if (limelightHasData) {
            dropouts++;   // the data just stopped
        }
        limelightHasData = fresh;
        return result;
    }

    /**
     * Starts the background helper that keeps the Limelight on PIPELINE_INDEX, if it isn't running. It runs
     * in the background because asking the Limelight to switch can take up to 15 s when it's half awake,
     * and the robot must never wait for that.
     */
    private void keepPipelineHelperRunning() {
        lastUsedMs = System.currentTimeMillis();
        if (helperStopped || (pipelineHelper != null && pipelineHelper.isAlive())) return;
        final Thread program = Thread.currentThread();
        pipelineHelper = new Thread(() -> pipelineHelperLoop(program), "Limelight pipeline helper");
        pipelineHelper.setDaemon(true);
        pipelineHelper.start();
    }

    private void pipelineHelperLoop(Thread program) {
        while (!helperStopped && program.isAlive()
                && System.currentTimeMillis() - lastUsedMs < HELPER_IDLE_STOP_MS) {
            LLResult result = limelight.getLatestResult();
            boolean fresh = result != null && result.getStaleness() <= MAX_RESULT_AGE_MS;
            if (fresh && result.getPipelineIndex() == PIPELINE_INDEX) {
                pipelineOk = true;
            } else {
                // No data yet (booting, unplugged), or on another pipeline: ask it to switch. If it can't
                // be reached, this fails and is tried again next time.
                pipelineOk = false;
                try {
                    limelight.pipelineSwitch(PIPELINE_INDEX);
                } catch (RuntimeException e) {
                    // tried again next time
                }
            }
            try {
                Thread.sleep(PIPELINE_CHECK_MS);
            } catch (InterruptedException e) {
                return;
            }
        }
    }

    // =====================================================================================
    // PART B - AUTO RPM FROM TAG DISTANCE
    // =====================================================================================
    private void updateMotor() {
        // Measure the distance every loop (even while stopped), so the motor starts at the right speed
        measureDistance();

        if (motorMode == MotorMode.MANUAL) {
            targetRpm = manualRpm;
        } else if (motorMode != MotorMode.STOPPED) {
            if (haveDistance) {
                // Speed from the table. With no distance this loop (tags out of view), this is the speed
                // for the last distance measured, so the motor keeps its speed.
                targetRpm = Range.clip(table.rpmFor(smoothedDistanceIn), 0.0, MAX_RPM);
                motorMode = (rawDistanceIn > 0.0) ? MotorMode.AUTO : MotorMode.HOLDING;
            } else {
                // No distance measured yet since START
                motorMode = MotorMode.WAITING_FOR_TAG;
                targetRpm = DEFAULT_RPM;
            }
        }

        if (motorMode == MotorMode.STOPPED) {
            // Cut power (coast) rather than commanding 0 velocity, which would actively brake
            motor.setPower(0.0);
        } else {
            motor.setVelocity(targetRpm * TICKS_PER_REV / 60.0);
        }

        actualRpm = motor.getVelocity() * 60.0 / TICKS_PER_REV;
        updateReadyToShoot();
    }

    /** Works out upToSpeed and readyToShoot (see AT_SPEED_TOLERANCE_RPM and FEED_PAUSE_RPM). */
    private void updateReadyToShoot() {
        if (motorMode == MotorMode.STOPPED) {
            spinTimer.reset();
            steadyTimer.reset();
            steadyRpm = actualRpm;
            steadyTargetRpm = targetRpm;
            upToSpeed = false;
            leveledOff = false;
            readyToShoot = false;
            return;
        }

        // Has the RPM (and the target) stayed steady?
        if (Math.abs(actualRpm - steadyRpm) > LEVELED_OFF_RPM || Math.abs(targetRpm - steadyTargetRpm) > LEVELED_OFF_RPM) {
            steadyRpm = actualRpm;
            steadyTargetRpm = targetRpm;
            steadyTimer.reset();
        }

        boolean closeEnough = Math.abs(actualRpm - targetRpm) <= AT_SPEED_TOLERANCE_RPM;
        leveledOff = !closeEnough && actualRpm < targetRpm
                && actualRpm >= LEVELED_OFF_MIN_FRACTION * targetRpm
                && spinTimer.seconds() >= LEVELED_OFF_MIN_SEC
                && steadyTimer.seconds() >= LEVELED_OFF_SEC;
        upToSpeed = closeEnough || leveledOff;

        if (section != Section.LOCKED) {
            readyToShoot = false;
        } else if (!readyToShoot) {
            if (upToSpeed) {
                readyToShoot = true;
                // The speed the shots should come back up to: the target, or as fast as the motor goes
                feedReferenceRpm = Math.min(targetRpm, actualRpm + AT_SPEED_TOLERANCE_RPM);
            }
        } else if (actualRpm < Math.min(targetRpm, feedReferenceRpm) - FEED_PAUSE_RPM
                || actualRpm > targetRpm + FEED_PAUSE_RPM) {
            // The shots slowed it down too much (or the target changed): wait until it's back up to speed
            readyToShoot = false;
        }
    }

    /**
     * Reads the floor distance to the middle of the row of the tag being followed, in inches, into
     * rawDistanceIn (0 if there is no good reading this loop), and updates the smoothed distance the RPM
     * is based on. Every tag of the row in view with 3D data gives one measurement; it uses the middle one.
     */
    private void measureDistance() {
        rawDistanceIn = 0.0;
        noDataFromTag = false;
        distanceSource = ShooterRpmTable.DistanceSource.NONE;
        distanceTagCount = 0;
        if (tag == null) return;
        lastTyDeg = tag.getTargetYDegrees();

        double distance = 0.0;
        int[] row = rowOf(tag.getFiducialId());
        if (row != null && ShooterRpmTable.DISTANCE_METHOD != ShooterRpmTable.DistanceMethod.TY_ONLY) {
            // The 3D data says where the camera is compared to each tag: the floor distance from the camera
            // to the middle of the row (in the plane of the tags), from each tag of the row in view
            List<Double> distances = new ArrayList<>();
            for (LLResultTypes.FiducialResult t : tagsInView) {
                if (placeInRow(row, t.getFiducialId()) < 0) continue;
                Position camera = cameraFromTagInches(t);
                if (camera == null) continue;
                distances.add(Math.hypot(sidewaysFromTag(camera) - inchesFromTagToRowMiddle(t.getFiducialId()), camera.z));
            }
            if (!distances.isEmpty()) {
                distance = median(distances);
                distanceSource = ShooterRpmTable.DistanceSource.TAG_3D;
                distanceTagCount = distances.size();
            }
        }
        if (distanceSource == ShooterRpmTable.DistanceSource.NONE) {
            // No 3D data: ShooterRpmTable's way (the ty estimate, if DISTANCE_METHOD allows it), to the tag
            ShooterRpmTable.DistanceReading reading = ShooterRpmTable.measureFloorDistance(tag);
            distance = reading.inches;
            distanceSource = reading.source;
        }

        if (distance < MIN_VALID_DISTANCE_IN || distance > MAX_VALID_DISTANCE_IN) {
            noDataFromTag = true;
            distanceSource = ShooterRpmTable.DistanceSource.NONE;
            return;
        }

        rawDistanceIn = distance;
        if (!haveDistance) {
            smoothedDistanceIn = distance;   // first reading: start the filter right there
            haveDistance = true;
        } else {
            smoothedDistanceIn += DISTANCE_SMOOTHING * (distance - smoothedDistanceIn);
        }
    }

    /**
     * Why the speed is what it is. Past either end of the table the RPM does not change any more, so say
     * so: that is what it looks like when the motor seems "stuck".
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

    private String readyToShootText() {
        if (motorMode == MotorMode.STOPPED) return "no: the motor is off";
        if (readyToShoot()) return "YES: locked on and up to speed";
        if (section != Section.LOCKED && !upToSpeed) return "no: not locked on, and the motor is not up to speed";
        if (section != Section.LOCKED) return "no: the turret is not locked on";
        return "no: waiting for the motor to get up to speed";
    }

    // =====================================================================================
    // PART A - reading the camera
    // =====================================================================================

    /**
     * Reads the newest Limelight result, picks out the tag the current section wants, and works out aimTx:
     * the tx of the aim spot (the middle of the Cell above that tag's row).
     */
    private void lookForTag() {
        LLResult result = readLimelight();
        tagsInView = limelightHasData ? result.getFiducialResults() : null;
        noteTargetsInView();

        tag = findTag(tagsInView);
        if (tag == null) return;

        // Sections 2 and 3 may switch to another tag of the same row: it aims at the same spot
        if (section != Section.SEARCH) followedTagId = tag.getFiducialId();

        aimTx = aimTxFrom(tagsInView, tag);
        sinceTagSeen.reset();
        checkRow(tagsInView);

        // The SDK reads the Limelight more often than the camera takes pictures, so the same frame can come
        // back several times. Add each camera frame to the vibration filter only once. (A timestamp of 0
        // means the Limelight did not send one: then every reading counts.)
        double frameTime = result.getTimestamp();
        if (frameTime == 0 || frameTime != lastFrameTime) addToFilter(aimTx);
        lastFrameTime = frameTime;
    }

    /** Remembers when the camera last saw any tag in TARGET_TAG_IDS (for secondsSinceTargetSeen()). */
    private void noteTargetsInView() {
        if (tagsInView == null) return;
        for (LLResultTypes.FiducialResult t : tagsInView) {
            if (isTarget(t.getFiducialId())) {
                sinceTargetSeen.reset();
                targetEverSeen = true;
                return;
            }
        }
    }

    /**
     * Adds one camera frame's tx to the vibration filter and updates steadyTx: the median of the last
     * TX_FILTER_FRAMES frames, averaged over the last TX_AVERAGE_SEC.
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

        double now = clock.seconds();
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

    private static boolean isTarget(int tagId) {
        for (int targetId : TARGET_TAG_IDS) {
            if (tagId == targetId) return true;
        }
        return false;
    }

    /**
     * Section 1 wants any tag in TARGET_TAG_IDS. Sections 2 and 3 want only the tags of the row they are
     * following (every tag of a row aims at the same spot), so the camera does not jump to the other row
     * when both are in view.
     */
    private boolean isWanted(int tagId) {
        return isTarget(tagId) && (section == Section.SEARCH || inSameRow(tagId, followedTagId));
    }

    /**
     * Which of two wanted tags to follow. Section 1: the bigger (closer) one. Sections 2 and 3: the one
     * nearer the middle of the row (it stays in view while the turret aims at the middle), then the one
     * followed on the last loop (so it doesn't switch back and forth between the middle two), then the
     * bigger one.
     */
    private boolean isBetter(LLResultTypes.FiducialResult a, LLResultTypes.FiducialResult b) {
        if (section != Section.SEARCH) {
            double aFromMiddle = Math.abs(inchesFromTagToRowMiddle(a.getFiducialId()));
            double bFromMiddle = Math.abs(inchesFromTagToRowMiddle(b.getFiducialId()));
            if (aFromMiddle != bFromMiddle) return aFromMiddle < bFromMiddle;
            if (a.getFiducialId() == followedTagId) return true;
            if (b.getFiducialId() == followedTagId) return false;
        }
        return a.getTargetArea() > b.getTargetArea();
    }

    // =====================================================================================
    // PART A - the aim spot (the middle of the Cell opening, see TAG_ROWS)
    // =====================================================================================

    /**
     * The tx of the aim spot this frame. Each tag of the followed tag's row in view with 3D data gives an
     * estimate (its own tx, plus how far right of it the aim spot looks from where the camera is); it uses
     * the middle one, so one bad reading cannot pull the aim. A frame without 3D data keeps the last offset
     * worked out for the same tag; with none yet, the turret aims at the tag itself.
     */
    private double aimTxFrom(List<LLResultTypes.FiducialResult> tags, LLResultTypes.FiducialResult best) {
        int[] row = rowOf(best.getFiducialId());
        aimTagCount = 0;
        if (row == null) return best.getTargetXDegrees();   // a tag in no row: aim at the tag itself

        List<Double> estimates = new ArrayList<>();
        for (LLResultTypes.FiducialResult t : tags) {
            if (placeInRow(row, t.getFiducialId()) < 0) continue;
            Position camera = cameraFromTagInches(t);
            if (camera == null) continue;
            estimates.add(t.getTargetXDegrees() + degreesToAimSpot(camera, t.getFiducialId(), t.getTargetYDegrees()));
        }
        if (!estimates.isEmpty()) {
            double aim = median(estimates);
            aimTagCount = estimates.size();
            aimOffsetDeg = aim - best.getTargetXDegrees();
            aimOffsetTagId = best.getFiducialId();
            return aim;
        }
        if (aimOffsetTagId != best.getFiducialId()) {
            aimOffsetDeg = 0.0;
            aimOffsetTagId = NO_TAG;
        }
        return best.getTargetXDegrees() + aimOffsetDeg;
    }

    /**
     * Degrees from a tag to the aim spot, as the camera sees them: positive if the aim spot is to the right
     * of the tag in the picture.
     *
     * @param camera where the camera is compared to the tag (cameraFromTagInches)
     * @param tagId  the tag
     * @param tyDeg  the tag's ty
     */
    private static double degreesToAimSpot(Position camera, int tagId, double tyDeg) {
        // Seen from above: the camera is "right" inches to the right of the tag and "out" inches out from
        // the tags. The aim spot is inchesFromTagToAimSpot to the right of the tag and AIM_BEHIND_TAGS_IN
        // behind it. The angle between the tag and the aim spot, along the floor:
        double right = sidewaysFromTag(camera);
        double out = Math.abs(camera.z);
        double alongFloor = Math.atan2(inchesFromTagToAimSpot(tagId) - right, out + AIM_BEHIND_TAGS_IN)
                - Math.atan2(-right, out);

        // The camera looks up (or down) at the tag, which makes a sideways angle look a little different
        // in its picture: scale by the cosine of the angle up to the tag, over the cosine of ty. This
        // makes tx of the aim spot exactly 0 when the turret points straight at it.
        double floor = Math.hypot(camera.x, camera.z);
        double cosUp = floor / Math.hypot(floor, camera.y);
        return Math.toDegrees(alongFloor) * cosUp / Math.cos(Math.toRadians(tyDeg));
    }

    /** How far right of the tag (as seen when you face the tags) the aim spot is, in inches. */
    private static double inchesFromTagToAimSpot(int tagId) {
        return inchesFromTagToRowMiddle(tagId) + AIM_TRIM_IN;
    }

    /**
     * How far right of the tag (as seen when you face the tags) the middle of its row (the middle of the
     * Cell opening) is, in inches (TAG_X_IN_ROW_IN). 0 for a tag in no row.
     */
    private static double inchesFromTagToRowMiddle(int tagId) {
        int[] row = rowOf(tagId);
        if (row == null) return 0.0;
        int place = placeInRow(row, tagId);
        return place < TAG_X_IN_ROW_IN.length ? -TAG_X_IN_ROW_IN[place] : 0.0;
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
     * Where the camera is compared to the tag, from the Limelight's 3D data (its "camera pose in target
     * space"), in inches: x sideways along the tags, y down, z out from the tags. null if the Limelight
     * sent no 3D data for the tag. The same reading ShooterRpmTable measures distance with.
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

    private static double median(List<Double> values) {
        double[] sorted = new double[values.size()];
        for (int i = 0; i < sorted.length; i++) sorted[i] = values.get(i);
        Arrays.sort(sorted);
        int middle = sorted.length / 2;
        return (sorted.length % 2 == 1) ? sorted[middle] : (sorted[middle - 1] + sorted[middle]) / 2.0;
    }

    /**
     * The "Row check" on the Driver Hub. With two or more tags of the followed row in view, it takes the
     * two farthest apart in TAG_ROWS and checks the settings against them:
     *   - order: the one listed first in TAG_ROWS should be farther left in the camera's picture
     *   - 3D sideways: the 3D data should put the camera farther right of the left tag than of the right
     *     one (TAG_X_POINTS_RIGHT)
     *   - spacing: how far apart the 3D data puts the two tags, against TAG_X_IN_ROW_IN
     * The result stays on the Driver Hub until the next time two tags of a row are in view.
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

        double measured = Math.abs(cameraFromFirst.x - cameraFromLast.x);
        double expected = Math.abs(inchesFromTagToRowMiddle(first.getFiducialId())
                - inchesFromTagToRowMiddle(last.getFiducialId()));
        boolean spacingRight = Math.abs(measured - expected) <= 0.1 * expected;
        rowCheck = text + String.format(spacingRight
                ? ", %.1f in apart (TAG_X_IN_ROW_IN: %.1f)"
                : ", %.1f IN APART, BUT TAG_X_IN_ROW_IN SAYS %.1f (check the tag size in the Limelight's"
                        + " AprilTag pipeline, and TAG_X_IN_ROW_IN)", measured, expected);
    }

    // =====================================================================================
    // PART A, SECTION 1 - SEARCH
    // The turret sweeps back and forth across its whole travel until it sees one of TARGET_TAG_IDS.
    // =====================================================================================
    private void section1Search(double dt) {
        // While swinging around to the far side for a tag (see goAroundTheOtherWay), ignore tags until the
        // turret is past the middle of its travel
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

        // Turn around at each end of the travel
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
    // The turret keeps turning until tx of the aim spot is zero.
    // =====================================================================================
    private void section2Align(double dt) {
        if (tagIsLost()) {
            goBackToSearch();
            return;
        }
        // Out of sight for a moment (shaking can make the camera miss a few frames): hold still. The
        // on-target count waits instead of starting over, so missed frames cannot block the lock.
        if (tag == null) return;

        // The turret is pressed against an end of its travel and the target has stayed well past it:
        // swing around and center it from the other side
        if (shouldGoAround(dt)) {
            goAroundTheOtherWay();
            return;
        }

        // Turn by this frame's tx, so the turret keeps up with a moving target
        turnToward(aimTx, dt);

        // Locked once the steady tx has stayed at zero for LOCK_CONFIRM_SEC. A target just past the end
        // the turret is pressed against counts too: the turret is as close as it can get.
        double past = degreesPastTheEnd();
        boolean centered = Math.abs(steadyTx) <= ON_TARGET_DEG || (past > 0 && past <= GO_AROUND_DEG);
        if (centered) onTargetSec += dt;
        else onTargetSec = 0;
        if (onTargetSec >= LOCK_CONFIRM_SEC) section = Section.LOCKED;
    }

    // =====================================================================================
    // PART A, SECTION 3 - LOCKED
    // Locked on. If anything moves, the turret keeps the camera on the aim spot.
    // =====================================================================================
    private void section3Locked(double dt) {
        if (tagIsLost()) {
            goBackToSearch();
            return;
        }
        if (tag == null) return;   // out of sight for a moment: hold still

        // The robot turned the target well past an end of the turret's travel: swing around and find it
        // from the other side, instead of pressing against the end
        if (shouldGoAround(dt)) {
            goAroundTheOtherWay();
            return;
        }

        // The steady tx only leaves zero when the target or the robot really moves (shaking alone
        // averages out), and only then does the turret turn to follow
        if (Math.abs(steadyTx) > ON_TARGET_DEG) turnToward(aimTx, dt);
    }

    // =====================================================================================
    // PART A - shared by the sections
    // =====================================================================================

    /**
     * Turns the camera toward the aim spot. The turn speed is proportional to tx, so the camera moves
     * quickly when the spot is far off center and eases to a stop as tx reaches zero.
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

    private boolean tagIsLost() {
        return tag == null && sinceTagSeen.seconds() > LOST_TIMEOUT_SEC;
    }

    /**
     * How many degrees past an end of its travel the aim spot is, when the turret is pressed against
     * that end. 0 if the turret is not at an end, or the spot is not past it.
     */
    private double degreesPastTheEnd() {
        double change = steadyTx / SERVO_RANGE_DEG;
        double target = servoPosition + (HIGHER_POSITION_TURNS_RIGHT ? change : -change);
        if (servoPosition <= SERVO_MIN_POS && target < SERVO_MIN_POS) return (SERVO_MIN_POS - target) * SERVO_RANGE_DEG;
        if (servoPosition >= SERVO_MAX_POS && target > SERVO_MAX_POS) return (target - SERVO_MAX_POS) * SERVO_RANGE_DEG;
        return 0;
    }

    /**
     * True once the aim spot has stayed more than GO_AROUND_DEG past the end the turret is pressed against
     * for GO_AROUND_SEC, if the turret can reach the same direction the other way around (one full turn
     * away), which with 180 degrees of travel each way it always can.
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

    /** Back to Section 1, sweeping first toward the side where the target was last seen. */
    private void goBackToSearch() {
        boolean lastSeenOnRight = aimTx > 0;
        searchDirection = (lastSeenOnRight == HIGHER_POSITION_TURNS_RIGHT) ? +1 : -1;
        followedTagId = NO_TAG;
        goingAround = false;
        clearFilter();   // the next tag starts the filter fresh
        section = Section.SEARCH;
    }

    // =====================================================================================
    // Driver Hub text
    // =====================================================================================

    /** Where the turret points: "35 deg LEFT of its start (servo 0.389)". */
    private String turretText() {
        double degreesLeft = (servoPosition - SERVO_START_POS) * SERVO_RANGE_DEG * (HIGHER_POSITION_TURNS_RIGHT ? -1 : 1);
        String where = Math.abs(degreesLeft) < 0.5 ? "at its start"
                : String.format("%.0f deg %s of its start", Math.abs(degreesLeft), degreesLeft > 0 ? "LEFT" : "RIGHT");
        String end = (servoPosition <= SERVO_MIN_POS || servoPosition >= SERVO_MAX_POS) ? ", at the END of its travel" : "";
        return String.format("%s%s (servo %.3f, travel %.0f deg each way)", where, end, servoPosition,
                TURRET_TRAVEL_EACH_WAY_DEG);
    }

    private static String txText(double txDegrees) {
        if (Math.abs(txDegrees) < 0.05) return "0.0 deg (centered)";
        return String.format("%.1f deg %s of center", Math.abs(txDegrees), txDegrees > 0 ? "right" : "left");
    }

    /** What Sections 2 and 3 aim at: "the Cell above tags 30-33", or "AprilTag 37" */
    private String followedText() {
        int[] row = rowOf(followedTagId);
        if (row == null) return "AprilTag " + followedTagId;
        return "the Cell above tags " + idsText(row, " and ");
    }

    /** Where the turret aims this frame, and how the spot was found. */
    private String aimText() {
        int id = tag.getFiducialId();
        int[] row = rowOf(id);
        if (row == null) return String.format("tag %d itself (it is in no row in TAG_ROWS)", id);
        String spot = AIM_TRIM_IN == 0.0 ? "middle of the Cell"
                : String.format("%.1f in %s of the middle of the Cell (AIM_TRIM_IN)", Math.abs(AIM_TRIM_IN),
                        AIM_TRIM_IN > 0 ? "right" : "left");
        if (aimTagCount > 0) {
            return String.format("%s above tags %s, from %d tag%s", spot, idsText(row, " and "),
                    aimTagCount, aimTagCount == 1 ? "" : "s");
        }
        if (aimOffsetTagId == id) {
            return String.format("%s above tags %s (from an earlier frame: no 3D data in this one)", spot,
                    idsText(row, " and "));
        }
        return String.format("tag %d ITSELF: no 3D data from the Limelight, so it can't find the middle"
                + " of the row (check the AprilTag pipeline's 3D settings)", id);
    }

    /** Tag ids for the Driver Hub: "30-37" if they count up or down by 1, else "30, 32 or 35". */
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
