// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/LimelightTagLockRpmStepUp.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.List;

/*
 * Limelight Tag Lock + Motor RPM Step Up, combined into one OpMode, with the intake.
 * (LimelightTagLock.java and OBMotorRpmStepUp.java, running side by side.)
 *
 * The parts run at the same time and do not affect each other:
 *
 * PART A - LIMELIGHT TAG LOCK (automatic, no buttons)
 *   The Limelight 3A is on a turret that a servo turns left and right. It finds AprilTag
 *   34, 35, 36 or 37, centers the camera on it, and stays locked on. If more than one is in
 *   view, it picks the biggest (closest) one and sticks with it. It runs in three sections,
 *   and the Driver Station shows which one is running:
 *
 *     SECTION 1 - SEARCH   The servo slowly sweeps the camera back and forth until the Limelight
 *                          sees AprilTag 34, 35, 36 or 37.
 *     SECTION 2 - ALIGN    The servo keeps adjusting its position until tx is zero degrees.
 *                          (tx is the Limelight's horizontal angle from the center of its view
 *                          to the tag. It is positive when the tag is to the right.)
 *     SECTION 3 - LOCKED   The target is locked. If the tag or the robot moves, the servo turns
 *                          the camera to keep tx at zero.
 *
 *   If the tag stays out of sight for LOST_TIMEOUT_SEC in Section 2 or 3, it goes back to
 *   Section 1 and sweeps toward the side where the tag was last seen.
 *
 *   The goBILDA RGB Indicator Light shows what the camera is doing:
 *     red = Section 1, searching     yellow = Section 2, aligning     green = Section 3, locked
 *     off = the Limelight is not sending data
 *   Change the colors with the LIGHT_ settings below. The light is optional: without "rgbLight"
 *   in the Robot Configuration, the program runs the same and the Driver Station says so.
 *
 * PART B - MOTOR RPM STEP UP (gamepad1) for a goBILDA 6000 RPM (5203 Yellow Jacket, 1:1) motor
 *   When you press PLAY the motor spins up to START_RPM (3800). Speed is closed-loop (setVelocity),
 *   so it holds RPM under load. One step per press; holding a button does not keep stepping.
 *     - A:               +100 RPM (caps at 6000 RPM)
 *     - B:               -100 RPM (bottoms out at 100 RPM; use Dpad down to fully stop)
 *     - Dpad down:       STOP (motor coasts down)
 *     - A while stopped: restart at START_RPM (3800)
 *   The Driver Station also shows the floor distance to the tag, measured the same way as in
 *   "Limelight Tag Lock + Auto RPM" (see ShooterRpmTable). It does not change the speed. To check
 *   the auto RPM rule (3800 RPM at 130 cm, +-6 RPM per cm, in ShooterRpmTable): at a few distances,
 *   step the RPM until the shots land, then compare with the rule.
 *
 * PART C - INTAKE (gamepad1), two motors that always get the same power
 *     - Right trigger (RT), hold:  run the intake
 *     - Right bumper (RB), hold:   run the intake backwards (wins if RT is held too)
 *
 * Robot Configuration:
 *   - Limelight 3A (plugged into USB, listed with the webcams)        name: "limelight"
 *   - goBILDA 5-turn servo, in servo mode (not continuous), that
 *     turns the turret, on a servo port, type Servo                   name: "camServo"
 *   - goBILDA 6000 RPM motor, on a motor port                         name: "spinMotor"
 *   - goBILDA RGB Indicator Light, on a servo port, type Servo        name: "rgbLight"
 *   - The two intake motors, on motor ports                           names: "intakeLeft", "intakeRight"
 *
 * Limelight pipeline (set up in the Limelight web interface):
 *   - PIPELINE_INDEX must be an AprilTag pipeline (family 36h11)
 *
 * Before the first run, check the intake motor directions (INTAKE_LEFT_DIRECTION and
 * INTAKE_RIGHT_DIRECTION below), and the "Camera servo" settings below:
 *   - SERVO_START_POS (0.32) and TURRET_TRAVEL_DEG (360): Init sends the turret to servo 0.32,
 *     and it turns at most 360 degrees from there (servo 0.32 to 0.97), sweeping back and forth
 *     across that range in Section 1. Lower TURRET_TRAVEL_DEG if the cable gets pulled tight.
 *   - HIGHER_POSITION_TURNS_RIGHT: if the camera turns AWAY from the tag in Section 2 (the
 *     Driver Station flips between Section 1 and 2 and never reaches 3), flip it.
 *
 * If the camera swings back and forth across the tag instead of settling, lower TRACK_GAIN.
 * If the turret twitches or will not lock while the motors shake the robot, raise ON_TARGET_DEG
 * to 1.0.
 * If the motor spins the wrong way, flip MOTOR_DIRECTION.
 */
@TeleOp(name = "Limelight Tag Lock + RPM Step Up", group = "Test")
public class LimelightTagLockRpmStepUp extends LinearOpMode {

    // =========================
    // Hardware names (must match the Robot Configuration)
    // =========================
    private static final String LIMELIGHT_NAME    = "limelight";
    private static final String CAM_SERVO_NAME    = "camServo";
    private static final String MOTOR_NAME        = "spinMotor";
    private static final String LIGHT_NAME        = "rgbLight";
    private static final String INTAKE_LEFT_NAME  = "intakeLeft";
    private static final String INTAKE_RIGHT_NAME = "intakeRight";

    private static final String BUTTONS_TEXT = "A: +100 | B: -100 | Dpad down: STOP | RT: intake | RB: intake backwards";

    // =========================
    // PART A: AprilTag
    // =========================
    private static final int PIPELINE_INDEX = 0;              // Limelight pipeline set up for AprilTags
    private static final int[] TARGET_TAG_IDS = { 34, 35, 36, 37 };   // the tags this program looks for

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

    private static final double START_RPM = ShooterRpmTable.DEFAULT_RPM;   // 3800: shared by all the shooting programs
    private static final double STEP_RPM  = 100.0;
    private static final double MIN_RPM   = 100.0;  // lowest B can step down to while running
    private static final double MAX_RPM   = 6000.0;

    // Flip to REVERSE if the motor spins the wrong way
    private static final DcMotorSimple.Direction MOTOR_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // =========================
    // PART B: Distance to the tag (shown on the Driver Station; it does not change the speed)
    // =========================
    // Smooths out jitter in the distance reading, the same as in LimelightTagLockAutoRpm.
    // 1.0 = no smoothing (follows every reading), smaller = smoother but slower to react.
    private static final double DISTANCE_SMOOTHING = 0.3;

    // Readings outside this range are treated as bad data and ignored
    private static final double MIN_VALID_DISTANCE_IN = 2.0;     // 0 means the Limelight sent no 3D data
    private static final double MAX_VALID_DISTANCE_IN = 400.0;

    // =========================
    // PART C: Intake (the same settings as OB TeleOp Consolidated; changing them there does not
    // change this program)
    // =========================
    // A trigger counts as pressed once it is pushed in past this far (0 = let go, 1 = all the way)
    private static final double TRIGGER_PRESSED = 0.5;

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
    // Hardware
    // =========================
    private LimelightLink limelight;                  // the Limelight (see LimelightLink)
    private Servo camServo;
    private Servo light;                              // RGB indicator light, or null if not configured
    private DcMotorEx motor;
    private DcMotorEx intakeLeft;
    private DcMotorEx intakeRight;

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
    private double targetRpm = START_RPM;
    private boolean motorStopped = false;
    private boolean prevA = false;
    private boolean prevB = false;

    // Distance to the tag (for the Driver Station)
    private boolean haveDistance = false;    // true once a good distance has been measured
    private double smoothedDistanceIn = 0.0; // filtered distance
    private double rawDistanceIn = 0.0;      // this loop's reading (0 if none)
    private boolean noDataFromTag = false;   // tag in view but no usable distance from it
    private ShooterRpmTable.DistanceSource distanceSource = ShooterRpmTable.DistanceSource.NONE;
    private double lastTyDeg = 0.0;          // ty of the tag this loop, for the Driver Station

    // =========================
    // PART C state
    // =========================
    private double intakePower = 0.0;        // the power the intake motors were last given

    @Override
    public void runOpMode() {
        camServo = hardwareMap.get(Servo.class, CAM_SERVO_NAME);
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);

        // Intake. BRAKE so the rollers stop right away when you let go.
        intakeLeft = hardwareMap.get(DcMotorEx.class, INTAKE_LEFT_NAME);
        intakeRight = hardwareMap.get(DcMotorEx.class, INTAKE_RIGHT_NAME);
        intakeLeft.setDirection(INTAKE_LEFT_DIRECTION);
        intakeRight.setDirection(INTAKE_RIGHT_DIRECTION);
        intakeLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setIntakePower(0.0);

        // Motor setup. FLOAT so it coasts to a stop instead of slamming the brakes at high RPM.
        motor.setDirection(MOTOR_DIRECTION);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        ShooterRpmTable.applySpinPidf(motor);   // the shared speed control (USE_SPIN_PIDF)
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0.0);

        // A servo cannot report where it is, so send it to a known position to start from
        camServo.setPosition(servoPosition);

        // The light is optional: tryGet returns null, instead of stopping with an error, if there
        // is no "rgbLight" in the Robot Configuration. It stays off until Play.
        light = hardwareMap.tryGet(Servo.class, LIGHT_NAME);
        setLight(RgbIndicatorLight.OFF);

        // How often telemetry goes to the Driver Station over Wi-Fi. It was 11 ms (about 90 times a
        // second), which keeps the Wi-Fi link busy the whole run. 50 ms (20 times a second) is still
        // smooth to read and is much lighter on the Control Hub's Wi-Fi.
        telemetry.setMsTransmissionInterval(50);

        // Start reading the Limelight. This doesn't wait for it: if it is still booting, its data
        // starts when it's ready, and Play works either way (see LimelightLink).
        limelight = LimelightLink.create(hardwareMap, LIMELIGHT_NAME, PIPELINE_INDEX);

        // Until Play: show whether the Limelight is sending data. The turret already went to its start
        // position above; everything else (search, motor) waits for Play.
        while (opModeInInit()) {
            limelight.read();
            telemetry.addData("Status", "Ready. Press Play to search for AprilTag %s", targetIdsText());
            telemetry.addData("Limelight", limelight.statusText());
            telemetry.addData("Light", lightText());
            telemetry.addLine(String.format("Motor starts at %.0f RPM on Play", START_RPM));
            telemetry.addLine(BUTTONS_TEXT);
            telemetry.update();
            sleep(50);
        }
        loopTimer.reset();

        // Motor starts at START_RPM. Don't count a button that was already held when Play was pressed.
        targetRpm = START_RPM;
        motorStopped = false;
        prevA = gamepad1.a;
        prevB = gamepad1.b;

        while (opModeIsActive()) {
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

            // PART B: Motor RPM step up, and the distance to the tag for the Driver Station
            updateMotor();
            measureDistance();

            // PART C: Intake (RT runs it, RB runs it backwards)
            updateIntake();

            showTelemetry();
        }

        motor.setPower(0.0);
        setIntakePower(0.0);
        setLight(RgbIndicatorLight.OFF);
        limelight.stop();
    }

    // =====================================================================================
    // PART C - INTAKE - RT runs it, RB runs it backwards. RB wins if both are held, so a stuck
    // game piece can be pushed back out without letting go of RT first.
    // =====================================================================================
    private void updateIntake() {
        if (gamepad1.right_bumper) {
            setIntakePower(-INTAKE_REVERSE_POWER);
        } else if (gamepad1.right_trigger > TRIGGER_PRESSED) {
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
    // PART B - MOTOR RPM STEP UP
    // A: +100 RPM, B: -100 RPM, Dpad down: stop, A while stopped: restart at START_RPM.
    // =====================================================================================
    private void updateMotor() {
        // Edge detection: only step on the moment a button goes from released -> pressed
        boolean a = gamepad1.a;
        boolean b = gamepad1.b;
        boolean aPressed = a && !prevA;
        boolean bPressed = b && !prevB;
        prevA = a;
        prevB = b;

        if (gamepad1.dpad_down) {
            // Stop wins over everything else
            motorStopped = true;
        } else if (motorStopped) {
            // While stopped, A restarts at the starting speed; B does nothing
            if (aPressed) {
                targetRpm = START_RPM;
                motorStopped = false;
            }
        } else {
            if (aPressed) targetRpm += STEP_RPM;
            if (bPressed) targetRpm -= STEP_RPM;
            targetRpm = Range.clip(targetRpm, MIN_RPM, MAX_RPM);
        }

        if (motorStopped) {
            // Cut power (coast) rather than commanding 0 velocity, which would actively brake
            motor.setPower(0.0);
        } else {
            motor.setVelocity(rpmToTicksPerSec(targetRpm));
        }
    }

    /**
     * Reads the floor distance to the tag being tracked, in inches, into rawDistanceIn (0 if
     * there is no good reading this loop), and updates the smoothed distance. The same
     * measurement as LimelightTagLockAutoRpm, so the distances shown here match its auto RPM.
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
        LLResult result = limelight.read();   // null while the Limelight isn't sending data
        limelightHasData = result != null;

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
        telemetry.addData("Limelight", limelight.statusText());
        // PART A: Limelight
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

        // PART B: Distance (the same lines as Limelight Tag Lock + Auto RPM) and motor
        double actualRpm = ticksPerSecToRpm(motor.getVelocity());

        telemetry.addLine();
        if (rawDistanceIn > 0.0) {
            telemetry.addData("Floor distance", "%.1f in = %.0f cm (smoothed %.0f cm)", rawDistanceIn,
                    rawDistanceIn * ShooterRpmTable.CM_PER_INCH, smoothedDistanceIn * ShooterRpmTable.CM_PER_INCH);
            telemetry.addData("Measured with", distanceSource == ShooterRpmTable.DistanceSource.TAG_3D
                    ? "Limelight 3D data"
                    : String.format("ty estimate (ty %.1f deg, no 3D data from Limelight)", lastTyDeg));
        } else if (noDataFromTag) {
            telemetry.addData("Floor distance", "CAN'T MEASURE: " + ShooterRpmTable.noDistanceHelp());
        } else if (haveDistance) {
            telemetry.addData("Floor distance", "tag not in view (last %.0f cm)", smoothedDistanceIn * ShooterRpmTable.CM_PER_INCH);
        } else {
            telemetry.addData("Floor distance", "no tag seen yet");
        }

        telemetry.addData("Motor", motorStopped ? String.format("STOPPED (press A to restart at %.0f)", START_RPM) : "RUNNING");
        telemetry.addData("Target RPM", "%.0f", motorStopped ? 0.0 : targetRpm);
        telemetry.addData("Actual RPM", "%.0f", actualRpm);
        if (!motorStopped && targetRpm >= MAX_RPM) telemetry.addLine("At max (6000 RPM)");
        if (!motorStopped && targetRpm <= MIN_RPM) telemetry.addLine("At min (100 RPM) - Dpad down to stop");

        // PART C: Intake
        telemetry.addLine();
        telemetry.addData("Intake", intakePower > 0.0 ? "IN (RT)" : intakePower < 0.0 ? "BACKWARDS (RB)" : "off");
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
