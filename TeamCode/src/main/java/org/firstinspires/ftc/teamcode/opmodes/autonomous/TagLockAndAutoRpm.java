package org.firstinspires.ftc.teamcode.opmodes.autonomous;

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
import org.firstinspires.ftc.teamcode.opmodes.LimelightLink;
import org.firstinspires.ftc.teamcode.opmodes.RgbIndicatorLight;
import org.firstinspires.ftc.teamcode.opmodes.ShooterRpmTable;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * OB TeleOp Consolidated's turret tag lock (PART A) and auto RPM (PART B), for autos.
 *
 * This is a COPY of the TeleOp's code, with the same settings, so in an auto the turret aims and the spin
 * motor picks its speed exactly like in the TeleOp. The TeleOp doesn't use this class: changing a setting
 * in the TeleOp does not change it here, and the other way around. If you change one, change both.
 * (Except DEFAULT_RPM and the auto RPM rule: those are in ShooterRpmTable and shared.)
 * (How the tag lock and the auto RPM work, and how to tune them: see the TeleOp and
 * LimelightTagLockAutoRpm.)
 *
 * How it differs from the TeleOp:
 *   - No buttons: spinOn() and spinOff() do what LT and LB do.
 *   - The auto calls update() on every loop from START on. It reads the Limelight, aims the turret, sets
 *     the light and sets the spin motor's speed, like one pass of the TeleOp's loop.
 *   - No "Row check" on the Driver Hub. Use the TeleOp for that.
 *
 * The spin motor's speed is the auto RPM, the same as the TeleOp's: from the floor distance
 * (ShooterRpmTable.autoRpmForFloorDistance: 3800 RPM at 130 cm, 6 RPM more per cm farther and 6 less per
 * cm closer), and DEFAULT_RPM (3800) until the Limelight has measured a distance.
 *
 * The Limelight starts at INIT (new TagLockAndAutoRpm) and never holds up INIT or START (see
 * LimelightLink). Call readCameraOnly() in the Init loop so it keeps an eye on the Limelight.
 *
 * Robot Configuration (the same names as the TeleOp): Limelight 3A "limelight", turret servo "camServo",
 * goBILDA 6000 RPM motor "spinMotor", and the optional RGB light "rgbLight".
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
    // PART A: AprilTag (same as the TeleOp)
    // =========================
    private static final int PIPELINE_INDEX = 0;              // Limelight pipeline set up for AprilTags
    // The tags this program looks for: its alliance's two rows (see TAG_ROWS)
    private final int[] targetTagIds;

    // =========================
    // PART A: Aim at the middle of a row of tags (same as the TeleOp)
    // =========================
    // Each row's tag IDs in order from LEFT to RIGHT, as seen when you face the tags.
    // PLACEHOLDER ORDER, NOT CHECKED ON THE FIELD: check it with the TeleOp's "Row check" line.
    // Official BIOBUZZ manual 9.9: 30-33 red CELL opposite the audience, 34-37 red CELL audience side,
    // 38-41 blue CELL audience side, 42-45 blue CELL opposite the audience.
    public static final int[][] RED_TAG_ROWS = {
            { 30, 31, 32, 33 },
            { 34, 35, 36, 37 },
    };
    public static final int[][] BLUE_TAG_ROWS = {
            { 38, 39, 40, 41 },
            { 42, 43, 44, 45 },
    };
    private final int[][] tagRows;   // RED_TAG_ROWS or BLUE_TAG_ROWS
    private final boolean redAlliance;

    // Distance between the centers of two neighboring tags in a row, in inches. PLACEHOLDER.
    private static final double TAG_SPACING_IN = 6.0;

    // How far the END tags of a row (30, 33, 34, 37) are from the middle of the row, center to center,
    // in inches (same as the TeleOp). The official BIOBUZZ field (the FTC SDK's tag library) puts them
    // 6.5 in from the middle. With 1.5 * TAG_SPACING_IN (9 in), the turret aimed about 2.5 in past the
    // middle whenever it followed an end tag. Raise it if the aim on an end tag stops short of the
    // middle, lower it if it goes past.
    private static final double END_TAG_TO_MIDDLE_IN = 6.5;

    // Which way the Limelight's 3D data counts sideways (see the TeleOp)
    private static final boolean TAG_X_POINTS_RIGHT = true;

    // =========================
    // PART A: Camera servo (same as the TeleOp)
    // =========================
    // Degrees the turret turns when the servo goes from position 0.0 to 1.0 (see the TeleOp)
    private static final double SERVO_RANGE_DEG = 1620.0 * 60.0 / 176.0;

    // Servo position the turret starts at. The servo goes here when the auto is set up, and the
    // search starts here. It is one end of the turret's travel.
    private static final double SERVO_START_POS = 0.32;

    // How far the turret may turn from the start, toward higher servo positions
    private static final double TURRET_TRAVEL_DEG = 360.0;

    // Ends of the turret's travel, as servo positions
    private static final double SERVO_MIN_POS = SERVO_START_POS;
    private static final double SERVO_MAX_POS = Math.min(1.0, SERVO_START_POS + TURRET_TRAVEL_DEG / SERVO_RANGE_DEG);

    // true: a higher servo position turns the camera to the right (seen from behind the camera)
    private static final boolean HIGHER_POSITION_TURNS_RIGHT = false;

    // =========================
    // PART A, Section 1: search (same as the TeleOp)
    // =========================
    private static final double SEARCH_SPEED_DEG_PER_SEC = 60.0;

    // =========================
    // PART A, Sections 2 and 3: align and stay locked (same as the TeleOp)
    // =========================
    private static final double TRACK_GAIN = 5.0;
    private static final double ON_TARGET_DEG = 0.5;
    private static final double LOCK_CONFIRM_SEC = 0.25;
    private static final double LOST_TIMEOUT_SEC = 0.5;
    private static final int TX_FILTER_FRAMES = 3;
    private static final double TX_AVERAGE_SEC = 0.25;
    private static final double MAX_LOOP_SEC = 0.1;

    // When the turret is pressed against an end of its travel, a tag up to this far past that end
    // still counts as centered; farther than this, the turret swings around for it
    private static final double GO_AROUND_DEG = 2.0;
    // ...and it must stay that far past for this long
    private static final double GO_AROUND_SEC = 0.5;
    // Middle of the turret's travel, as a servo position
    private static final double MIDDLE_POS = (SERVO_MIN_POS + SERVO_MAX_POS) / 2;

    // =========================
    // PART A: RGB indicator light (same as the TeleOp)
    // =========================
    private static final double LIGHT_NO_DATA   = RgbIndicatorLight.OFF;     // Limelight not sending data
    private static final double LIGHT_SEARCHING = RgbIndicatorLight.RED;     // Section 1: looking for a tag
    private static final double LIGHT_ALIGNING  = RgbIndicatorLight.YELLOW;  // Section 2: centering on the tag
    private static final double LIGHT_LOCKED    = RgbIndicatorLight.GREEN;   // Section 3: locked on the tag
    // A new color must be asked for this long in a row before the light changes, so a late camera frame
    // or a tag seen for a moment can't make it flicker. Only 2 s with no data (isLost) turns it off.
    private static final double LIGHT_SETTLE_SEC = 0.3;

    private static final int NO_TAG = -1;

    // =========================
    // PART B: Motor (same as the TeleOp)
    // =========================
    private static final double TICKS_PER_REV = 28.0;
    private static final double MAX_RPM = 6000.0;
    // Speed used before the camera has measured a distance to a tag (no Limelight, or no tag seen yet).
    // Shared by all the shooting programs: change it in ShooterRpmTable.
    private static final double DEFAULT_RPM = ShooterRpmTable.DEFAULT_RPM;
    // Flip to REVERSE if the motor spins the wrong way
    private static final DcMotorSimple.Direction MOTOR_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // Only in the auto: "up to speed" = the actual RPM is this close to the target (the same as
    // RoadRunnerExampleAuto's spin motor)
    private static final double AT_SPEED_TOLERANCE_RPM = 100.0;

    // The speed for a distance comes from ShooterRpmTable.autoRpmForFloorDistance() (the same as the
    // TeleOp): 3800 RPM at 130 cm, 6 RPM more per cm farther and 6 less per cm closer.

    private static final double DISTANCE_SMOOTHING = 0.3;
    private static final double MIN_VALID_DISTANCE_IN = 2.0;
    private static final double MAX_VALID_DISTANCE_IN = 400.0;

    // =========================
    // Hardware
    // =========================
    private final LimelightLink limelight;           // the Limelight (see LimelightLink)
    private final Servo camServo;
    private final Servo light;                        // RGB indicator light, or null if not configured
    private final DcMotorEx motor;

    // =========================
    // PART A state
    // =========================
    private enum Section { SEARCH, ALIGN, LOCKED }

    private Section section = Section.SEARCH;
    private double servoPosition = SERVO_START_POS;   // where the servo is being told to go
    private int searchDirection = +1;                 // +1: servo position going up, -1: going down
    private boolean goingAround = false;              // swinging around to the far side for a tag
    private double pastTheEndSec = 0;                 // how long the tag has stayed past an end of travel
    private final ShooterRpmTable.SpinRamp spinRamp = new ShooterRpmTable.SpinRamp();
    private int followedTagId = NO_TAG;               // the tag Sections 2 and 3 aim with

    // What the camera sees on this loop
    private boolean limelightHasData;
    private List<LLResultTypes.FiducialResult> tagsInView;   // every tag in view, or null
    private LLResultTypes.FiducialResult tag;         // the target tag, or null if it is not in view
    private double aimTx;                             // tx of the spot the turret aims at

    // Aim at the middle of the row
    private double aimOffsetDeg = 0.0;
    private int aimOffsetTagId = NO_TAG;

    private double lightShowing = RgbIndicatorLight.OFF;
    private double lightWanted = Double.NaN;            // the color lightColor() asks for (LIGHT_SETTLE_SEC)
    private double lightWantedSinceSec = 0.0;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime sinceTagSeen = new ElapsedTime();
    private int onlyFirstTag = NO_TAG, onlyLastTag = NO_TAG; // lookOnlyFor(): the only tags wanted
    private double lastHeadingRad = Double.NaN;       // robot heading on the last update(heading)
    private boolean started = false;                  // false until the first update()
    private double onTargetSec = 0;

    // Vibration filter
    private final ArrayDeque<Double> recentTx = new ArrayDeque<>();
    private final ArrayDeque<double[]> recentMedians = new ArrayDeque<>();
    private double steadyTx;
    private double lastFrameTime = Double.NaN;
    private final ElapsedTime clock = new ElapsedTime();   // the TeleOp uses getRuntime() for this

    // =========================
    // PART B state
    // =========================
    private enum MotorMode { WAITING_FOR_TAG, AUTO, HOLDING, STOPPED }

    private MotorMode motorMode = MotorMode.STOPPED;
    private double targetRpm = DEFAULT_RPM;

    private boolean haveDistance = false;
    private double smoothedDistanceIn = 0.0;
    private double rawDistanceIn = 0.0;
    private boolean noDataFromTag = false;

    /**
     * Sets everything up like the TeleOp's Init: the turret goes to its start position, the motor and
     * light are off, and the Limelight starts (without waiting for it).
     */
    public TagLockAndAutoRpm(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    /** Same, for either alliance: red looks for tags 30-37, blue for tags 38-45. */
    public TagLockAndAutoRpm(HardwareMap hardwareMap, boolean redAlliance) {
        this.redAlliance = redAlliance;
        tagRows = redAlliance ? RED_TAG_ROWS : BLUE_TAG_ROWS;
        int count = 0;
        for (int[] row : tagRows) count += row.length;
        targetTagIds = new int[count];
        int i = 0;
        for (int[] row : tagRows) for (int id : row) targetTagIds[i++] = id;

        camServo = hardwareMap.get(Servo.class, CAM_SERVO_NAME);
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);

        // FLOAT so it coasts to a stop instead of slamming the brakes at high RPM
        motor.setDirection(MOTOR_DIRECTION);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        ShooterRpmTable.applySpinPidf(motor);   // the shared speed control (USE_SPIN_PIDF)
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0.0);

        // A servo cannot report where it is, so send it to a known position to start from
        camServo.setPosition(servoPosition);

        // The light is optional, and stays off until START
        light = hardwareMap.tryGet(Servo.class, LIGHT_NAME);
        setLight(RgbIndicatorLight.OFF);

        // Start reading the Limelight. This doesn't wait for it: if it is still booting, its data
        // starts when it's ready, and START works either way (see LimelightLink).
        limelight = LimelightLink.create(hardwareMap, LIMELIGHT_NAME, PIPELINE_INDEX);
    }

    /**
     * Before START: reads which tags the camera sees, for tagIdsInView() and limelightStatus(). Call it on
     * every Init loop. It doesn't move anything or start the tag lock: that starts with the first update(),
     * like the TeleOp's starts at Play.
     */
    public void readCameraOnly() {
        LLResult result = limelight.read();   // null while the Limelight isn't sending data
        limelightHasData = result != null;
        tagsInView = limelightHasData ? result.getFiducialResults() : null;
    }

    /** Is the Limelight sending data, and how many dropouts so far, for the Driver Hub. */
    public String limelightStatus() {
        return limelight.statusText();
    }

    /**
     * One pass of the TeleOp's loop for PART A and PART B, for an auto: call it on every loop from START on,
     * with the robot's heading from Road Runner (radians).
     *
     * The robot turns much faster in an auto (up to 180 degrees a second) than a driver turns it, too fast
     * for the camera alone to follow: the tag left the view and the turret searched or swung the wrong
     * way. So first, the turret turns back by however much the robot turned since the last loop, which
     * keeps it pointing the same way on the field. Then the TeleOp's tag lock corrects what's left.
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

    /** One pass of the TeleOp's loop for PART A and PART B, without making up for the robot turning. */
    public void update() {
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
        double color = lightColor();
        if (color != lightWanted) {
            lightWanted = color;
            lightWantedSinceSec = clock.seconds();
        }
        if (color != lightShowing && clock.seconds() - lightWantedSinceSec >= LIGHT_SETTLE_SEC) setLight(color);

        // PART B: Motor speed from tag distance
        updateMotor();
    }

    /**
     * Makes the turret look for and lock onto only tags firstTag to lastTag (one row), for an auto that
     * needs to know whether that row is in view. If it's locked on the other row, it lets go and searches
     * again. lookForAnyTag() goes back to the TeleOp's way (either row).
     */
    public void lookOnlyFor(int firstTag, int lastTag) {
        onlyFirstTag = firstTag;
        onlyLastTag = lastTag;
        if (section != Section.SEARCH && (followedTagId < firstTag || followedTagId > lastTag)) {
            goBackToSearch();
        }
    }

    /** Back to the TeleOp's way: lock onto either row. */
    public void lookForAnyTag() {
        onlyFirstTag = NO_TAG;
        onlyLastTag = NO_TAG;
    }

    /** Starts the spin motor, like LT. Its speed comes from the distance from the next update() on. */
    public void spinOn() {
        if (motorMode == MotorMode.STOPPED) motorMode = MotorMode.WAITING_FOR_TAG;
    }

    /** Stops the spin motor, like LB. It coasts down. */
    public void spinOff() {
        motorMode = MotorMode.STOPPED;
        motor.setPower(0.0);
    }

    /** True if the spin motor is running and within AT_SPEED_TOLERANCE_RPM of its target speed. */
    public boolean spinAtSpeed() {
        return motorMode != MotorMode.STOPPED && Math.abs(actualRpm() - targetRpm) <= AT_SPEED_TOLERANCE_RPM;
    }

    /** True while the turret is locked on (Section 3, the light is green). */
    public boolean isLocked() {
        return section == Section.LOCKED;
    }

    /** The ids of every AprilTag the camera saw on the last update() or readCameraOnly(). */
    public List<Integer> tagIdsInView() {
        List<Integer> ids = new ArrayList<>();
        if (tagsInView == null) return ids;
        for (LLResultTypes.FiducialResult t : tagsInView) ids.add(t.getFiducialId());
        return ids;
    }

    /** At the end: stops the motor, turns off the light and stops the Limelight. */
    public void stop() {
        spinOff();
        setLight(RgbIndicatorLight.OFF);
        limelight.stop();
    }

    /** Adds what the turret and the spin motor are doing to the Driver Hub (call telemetry.update() after). */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Limelight", limelight.statusText());
        switch (section) {
            case SEARCH: telemetry.addData("Turret", "1 - SEARCHING for %s AprilTag %d-%d",
                    redAlliance ? "RED" : "BLUE", targetTagIds[0], targetTagIds[targetTagIds.length - 1]); break;
            case ALIGN:  telemetry.addData("Turret", "2 - ALIGNING on %s", followedText()); break;
            case LOCKED: telemetry.addData("Turret", "3 - LOCKED on %s", followedText()); break;
        }
        if (!limelightHasData) telemetry.addData("tx", "waiting for Limelight data");
        else if (tag == null) telemetry.addData("tx", "tag not in view");
        else telemetry.addData("tx", "%.1f deg (this frame %.1f)", steadyTx, aimTx);
        telemetry.addData("Turret position", "%.0f deg from start (servo %.3f)",
                Math.abs(servoPosition - SERVO_START_POS) * SERVO_RANGE_DEG, servoPosition);
        telemetry.addData("Light", light == null ? "none" : RgbIndicatorLight.name(lightShowing));

        if (rawDistanceIn > 0.0) {
            telemetry.addData("Floor distance", "%.0f cm (smoothed %.0f cm)",
                    rawDistanceIn * ShooterRpmTable.CM_PER_INCH, smoothedDistanceIn * ShooterRpmTable.CM_PER_INCH);
        } else if (noDataFromTag) {
            telemetry.addData("Floor distance", "CAN'T MEASURE: " + ShooterRpmTable.noDistanceHelp());
        } else if (haveDistance) {
            telemetry.addData("Floor distance", "tag not in view (last %.0f cm)", smoothedDistanceIn * ShooterRpmTable.CM_PER_INCH);
        } else {
            telemetry.addData("Floor distance", "no tag seen yet");
        }
        switch (motorMode) {
            case WAITING_FOR_TAG: telemetry.addData("Spin motor", "DEFAULT %.0f RPM until the Limelight measures a distance", DEFAULT_RPM); break;
            case AUTO:            telemetry.addData("Spin motor", "AUTO from distance (%s)", ShooterRpmTable.autoRpmRuleText()); break;
            case HOLDING:         telemetry.addData("Spin motor", "HOLDING the speed for the last distance measured"); break;
            case STOPPED:         telemetry.addData("Spin motor", "STOPPED"); break;
        }
        telemetry.addData("Spin RPM", "%.0f (target %.0f)", actualRpm(),
                motorMode == MotorMode.STOPPED ? 0.0 : targetRpm);
    }

    private double actualRpm() {
        return motor.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    // =====================================================================================
    // PART B - AUTO RPM FROM TAG DISTANCE (the TeleOp's updateMotor() and measureDistance(),
    // without the buttons)
    // =====================================================================================
    private void updateMotor() {
        // Measure the distance every loop (even while stopped), so the motor starts at the right speed
        measureDistance();

        // No Limelight data for LimelightLink.LOST_SEC (2 s): it isn't connected, so forget the last
        // distance and go back to DEFAULT_RPM (3800). A shorter dropout keeps the speed.
        if (limelight.isLost()) haveDistance = false;

        if (motorMode != MotorMode.STOPPED) {
            if (haveDistance) {
                // Speed from the distance. With no distance this loop (tag out of view), this is the
                // speed for the last distance measured, so the motor keeps its speed.
                targetRpm = Range.clip(ShooterRpmTable.autoRpmForFloorDistance(smoothedDistanceIn), 0.0, MAX_RPM);
                motorMode = (rawDistanceIn > 0.0) ? MotorMode.AUTO : MotorMode.HOLDING;
            } else {
                // No distance measured yet since START (no Limelight, or no tag seen yet)
                motorMode = MotorMode.WAITING_FOR_TAG;
                targetRpm = DEFAULT_RPM;
            }
        }

        if (motorMode == MotorMode.STOPPED) {
            // Cut power (coast) rather than commanding 0 velocity, which would actively brake
            motor.setPower(0.0);
            spinRamp.stop();
        } else {
            // Rises gradually to the target (ShooterRpmTable.SPIN_RAMP_RPM_PER_SEC), so it doesn't overshoot
            motor.setVelocity(spinRamp.next(targetRpm, actualRpm()) * TICKS_PER_REV / 60.0);
        }
    }

    private void measureDistance() {
        rawDistanceIn = 0.0;
        noDataFromTag = false;
        if (tag == null) return;

        // 3D data if the Limelight sends it, otherwise the ty estimate (see ShooterRpmTable)
        ShooterRpmTable.DistanceReading reading = ShooterRpmTable.measureFloorDistance(tag);
        double distance = reading.inches;

        // Measure to the middle of the row instead of to the tag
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
        if (!haveDistance) {
            smoothedDistanceIn = distance;   // first reading: start the filter right there
            haveDistance = true;
        } else {
            smoothedDistanceIn += DISTANCE_SMOOTHING * (distance - smoothedDistanceIn);
        }
    }

    // =====================================================================================
    // PART A - reading the camera (the TeleOp's lookForTag(), without the Row check)
    // =====================================================================================
    private void lookForTag() {
        LLResult result = limelight.read();   // null while the Limelight isn't sending data
        limelightHasData = result != null;

        tagsInView = limelightHasData ? result.getFiducialResults() : null;
        tag = findTag(tagsInView);
        if (tag == null) return;

        // Sections 2 and 3 may switch to another tag of the same row: it aims at the same spot
        if (section != Section.SEARCH) followedTagId = tag.getFiducialId();

        aimTx = tag.getTargetXDegrees() + aimOffsetFor(tag);
        sinceTagSeen.reset();

        // Add each camera frame to the vibration filter only once
        double frameTime = result.getTimestamp();
        if (frameTime == 0 || frameTime != lastFrameTime) addToFilter(aimTx);
        lastFrameTime = frameTime;
    }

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

    private LLResultTypes.FiducialResult findTag(List<LLResultTypes.FiducialResult> tags) {
        if (tags == null) return null;

        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult candidate : tags) {
            if (!isWanted(candidate.getFiducialId())) continue;
            if (best == null || isBetter(candidate, best)) best = candidate;
        }
        return best;
    }

    private boolean isWanted(int tagId) {
        boolean isTarget = false;
        for (int targetId : targetTagIds) {
            if (tagId == targetId) isTarget = true;
        }
        if (onlyFirstTag != NO_TAG && (tagId < onlyFirstTag || tagId > onlyLastTag)) return false;
        return isTarget && (section == Section.SEARCH || inSameRow(tagId, followedTagId));
    }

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
    // PART A, SECTION 1 - SEARCH (same as the TeleOp)
    // =====================================================================================
    private void section1Search(double dt) {
        if (goingAround && (searchDirection > 0 ? servoPosition >= MIDDLE_POS : servoPosition <= MIDDLE_POS)) {
            goingAround = false;
        }
        if (tag != null && goingAround) clearFilter();
        else if (tag != null) {
            followedTagId = tag.getFiducialId();
            onTargetSec = 0;
            pastTheEndSec = 0;
            section = Section.ALIGN;
            return;
        }

        // A short dropout: wait here instead of sweeping past a tag the camera cannot report. But once
        // the Limelight has sent nothing for LimelightLink.LOST_SEC (or never has), keep sweeping: the
        // turret never sits dead, and it finds the tags as soon as the data comes back.
        if (!limelightHasData && !limelight.isLost()) return;

        servoPosition += searchDirection * SEARCH_SPEED_DEG_PER_SEC * dt / SERVO_RANGE_DEG;

        if (servoPosition >= SERVO_MAX_POS) {
            servoPosition = SERVO_MAX_POS;
            searchDirection = -1;
        } else if (servoPosition <= SERVO_MIN_POS) {
            servoPosition = SERVO_MIN_POS;
            searchDirection = +1;
        }
    }

    // =====================================================================================
    // PART A, SECTION 2 - ALIGN (same as the TeleOp)
    // =====================================================================================
    private void section2Align(double dt) {
        if (tagIsLost()) {
            goBackToSearch();
            return;
        }
        if (tag == null) return;

        if (shouldGoAround(dt)) {
            goAroundTheOtherWay();
            return;
        }

        turnToward(aimTx, dt);

        double past = degreesPastTheEnd();
        boolean centered = Math.abs(steadyTx) <= ON_TARGET_DEG || (past > 0 && past <= GO_AROUND_DEG);
        if (centered) onTargetSec += dt;
        else onTargetSec = 0;
        if (onTargetSec >= LOCK_CONFIRM_SEC) section = Section.LOCKED;
    }

    // =====================================================================================
    // PART A, SECTION 3 - LOCKED (same as the TeleOp)
    // =====================================================================================
    private void section3Locked(double dt) {
        if (tagIsLost()) {
            goBackToSearch();
            return;
        }
        if (tag == null) return;

        if (shouldGoAround(dt)) {
            goAroundTheOtherWay();
            return;
        }

        if (Math.abs(steadyTx) > ON_TARGET_DEG) turnToward(aimTx, dt);
    }

    // =====================================================================================
    // PART A - shared by the sections (same as the TeleOp)
    // =====================================================================================
    private double aimOffsetFor(LLResultTypes.FiducialResult tag) {
        int id = tag.getFiducialId();
        Position camera = cameraFromTagInches(tag);
        if (camera != null) {
            aimOffsetDeg = degreesToRowMiddle(camera, inchesToRowMiddle(id), tag.getTargetYDegrees());
            aimOffsetTagId = id;
        } else if (aimOffsetTagId != id) {
            aimOffsetDeg = 0.0;
            aimOffsetTagId = NO_TAG;
        }
        return aimOffsetDeg;
    }

    private static double degreesToRowMiddle(Position camera, double toMiddleIn, double tyDeg) {
        if (toMiddleIn == 0.0) return 0.0;

        double right = sidewaysFromTag(camera);
        double out = Math.abs(camera.z);
        double alongFloor = Math.atan2(toMiddleIn - right, out) - Math.atan2(-right, out);

        double floor = Math.hypot(camera.x, camera.z);
        double cosUp = floor / Math.hypot(floor, camera.y);
        return Math.toDegrees(alongFloor) * cosUp / Math.cos(Math.toRadians(tyDeg));
    }

    private double inchesToRowMiddle(int tagId) {
        int[] row = rowOf(tagId);
        if (row == null) return 0.0;
        int place = placeInRow(row, tagId);
        double toMiddle = ((row.length - 1) / 2.0 - place) * TAG_SPACING_IN;
        // The end tags: END_TAG_TO_MIDDLE_IN, toward the middle
        if (place == 0 || place == row.length - 1) toMiddle = Math.signum(toMiddle) * END_TAG_TO_MIDDLE_IN;
        return toMiddle;
    }

    private int[] rowOf(int tagId) {
        for (int[] row : tagRows) {
            if (placeInRow(row, tagId) >= 0) return row;
        }
        return null;
    }

    private static int placeInRow(int[] row, int tagId) {
        for (int i = 0; i < row.length; i++) {
            if (row[i] == tagId) return i;
        }
        return -1;
    }

    private boolean inSameRow(int tagA, int tagB) {
        if (tagA == tagB) return true;
        int[] row = rowOf(tagA);
        return row != null && row == rowOf(tagB);
    }

    private static Position cameraFromTagInches(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getCameraPoseTargetSpace();
        if (pose == null || pose.getPosition() == null) return null;

        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        if (p.x == 0.0 && p.y == 0.0 && p.z == 0.0) return null;
        return p;
    }

    private static double sidewaysFromTag(Position camera) {
        return TAG_X_POINTS_RIGHT ? camera.x : -camera.x;
    }

    private void turnToward(double txDegrees, double dt) {
        double degreesRight = TRACK_GAIN * txDegrees * dt;
        double positionChange = degreesRight / SERVO_RANGE_DEG;
        if (!HIGHER_POSITION_TURNS_RIGHT) positionChange = -positionChange;

        servoPosition = Range.clip(servoPosition + positionChange, SERVO_MIN_POS, SERVO_MAX_POS);
    }

    private double lightColor() {
        if (limelight.isLost()) return LIGHT_NO_DATA;
        switch (section) {
            case ALIGN:  return LIGHT_ALIGNING;
            case LOCKED: return LIGHT_LOCKED;
            default:     return LIGHT_SEARCHING;
        }
    }

    private void setLight(double color) {
        lightShowing = color;
        if (light != null) light.setPosition(color);
    }

    private boolean tagIsLost() {
        return tag == null && sinceTagSeen.seconds() > LOST_TIMEOUT_SEC;
    }

    private double degreesPastTheEnd() {
        double change = steadyTx / SERVO_RANGE_DEG;
        double target = servoPosition + (HIGHER_POSITION_TURNS_RIGHT ? change : -change);
        if (servoPosition <= SERVO_MIN_POS && target < SERVO_MIN_POS) return (SERVO_MIN_POS - target) * SERVO_RANGE_DEG;
        if (servoPosition >= SERVO_MAX_POS && target > SERVO_MAX_POS) return (target - SERVO_MAX_POS) * SERVO_RANGE_DEG;
        return 0;
    }

    private boolean shouldGoAround(double dt) {
        double past = degreesPastTheEnd();
        double travelDeg = (SERVO_MAX_POS - SERVO_MIN_POS) * SERVO_RANGE_DEG;
        if (past > GO_AROUND_DEG && 360.0 - past <= travelDeg) pastTheEndSec += dt;
        else pastTheEndSec = 0;
        return pastTheEndSec >= GO_AROUND_SEC;
    }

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
        lastFrameTime = Double.NaN;
    }

    private void goBackToSearch() {
        boolean lastSeenOnRight = aimTx > 0;
        searchDirection = (lastSeenOnRight == HIGHER_POSITION_TURNS_RIGHT) ? +1 : -1;
        followedTagId = NO_TAG;
        goingAround = false;
        clearFilter();
        section = Section.SEARCH;
    }

    /** What Sections 2 and 3 aim at: "the middle of tags 30-33 (using tag 31)", or "AprilTag 37" */
    private String followedText() {
        int[] row = rowOf(followedTagId);
        if (row == null) return "AprilTag " + followedTagId;
        return String.format("the middle of tags %d-%d (using tag %d)", row[0], row[row.length - 1], followedTagId);
    }
}
