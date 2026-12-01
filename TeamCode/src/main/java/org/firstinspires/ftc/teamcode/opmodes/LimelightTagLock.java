// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/LimelightTagLock.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

/*
 * Limelight 3A on a servo: find AprilTag 35 or 36, center the camera on it, and stay locked on.
 *
 * The Limelight is on a turret that a servo turns left and right. The program runs in three
 * sections, and the Driver Station shows which one is running:
 *
 *   SECTION 1 - SEARCH   The servo slowly sweeps the camera back and forth until the Limelight
 *                        sees AprilTag 35 or 36.
 *   SECTION 2 - ALIGN    The servo keeps adjusting its position until tx is zero degrees.
 *                        (tx is the Limelight's horizontal angle from the center of its view
 *                        to the tag. It is positive when the tag is to the right.)
 *   SECTION 3 - LOCKED   The target is locked. If the tag or the robot moves, the servo turns
 *                        the camera to keep tx at zero.
 *
 * If the tag stays out of sight for LOST_TIMEOUT_SEC in Section 2 or 3, the program goes back
 * to Section 1 and sweeps toward the side where the tag was last seen.
 *
 * The goBILDA RGB Indicator Light shows what the camera is doing:
 *   red = Section 1, searching     yellow = Section 2, aligning     green = Section 3, locked
 *   off = the Limelight is not sending data
 * Change the colors with the LIGHT_ settings below. The light is optional: without "rgbLight"
 * in the Robot Configuration, the program runs the same and the Driver Station says so.
 *
 * Robot Configuration:
 *   - Limelight 3A (plugged into USB, listed with the webcams)        name: "limelight"
 *   - goBILDA 5-turn servo, in servo mode (not continuous), that
 *     turns the turret, on a servo port, type Servo                   name: "camServo"
 *   - goBILDA RGB Indicator Light, on a servo port, type Servo        name: "rgbLight"
 *
 * Limelight pipeline (set up in the Limelight web interface):
 *   - PIPELINE_INDEX must be an AprilTag pipeline (family 36h11)
 *
 * Before the first run, check the "Camera servo" settings below:
 *   - With the gears apart, press Init so the servo goes to SERVO_START_POS (0.5, the middle of
 *     its 5 turns), then mesh the gears with the turret pointing straight ahead.
 *   - TURRET_LIMIT_DEG: the turret sweeps this far each way from straight ahead in Section 1,
 *     and tracking stops there. Lower it if the Limelight's cable gets pulled tight.
 *   - HIGHER_POSITION_TURNS_RIGHT: if the camera turns AWAY from the tag in Section 2 (the
 *     Driver Station flips between Section 1 and 2 and never reaches 3), flip it.
 *
 * If the camera swings back and forth across the tag instead of settling, lower TRACK_GAIN.
 */
@TeleOp(name = "Limelight Tag Lock", group = "Test")
public class LimelightTagLock extends LinearOpMode {

    // =========================
    // Hardware names (must match the Robot Configuration)
    // =========================
    private static final String LIMELIGHT_NAME = "limelight";
    private static final String CAM_SERVO_NAME = "camServo";
    private static final String LIGHT_NAME     = "rgbLight";

    // =========================
    // AprilTag
    // =========================
    private static final int PIPELINE_INDEX = 0;              // Limelight pipeline set up for AprilTags
    private static final int[] TARGET_TAG_IDS = { 35, 36 };   // the tags this program looks for

    // A result older than this means the Limelight has stopped sending data
    private static final long MAX_RESULT_AGE_MS = 250;

    // =========================
    // Camera servo
    // =========================
    // Degrees the turret turns when the servo goes from position 0.0 to 1.0. The servo is a
    // goBILDA 2000 Series 5-Turn Dual Mode Servo in servo mode: it turns 0.9 degrees per
    // microsecond of pulse, so the SDK's default 600-2400 us range turns it 1800 * 0.9 = 1620
    // degrees (4.5 turns). Its 60-tooth gear drives the 176-tooth turret gear:
    // 1620 * 60 / 176 = about 552 degrees of turret.
    // It turns the speeds below (in degrees) into servo movement, so close is good enough.
    private static final double SERVO_RANGE_DEG = 1620.0 * 60.0 / 176.0;

    // Servo position with the turret pointing straight ahead (0.5 = the middle of the 5 turns).
    // The servo goes here when you press Init, and the search sweeps around it.
    private static final double SERVO_START_POS = 0.5;

    // Farthest the turret may turn each way from straight ahead. The search sweeps between these
    // limits and tracking stops at them. The servo could turn the turret about 276 degrees each
    // way; 180 lets it point in any direction while twisting the Limelight's cable at most half
    // a turn each way. Lower it if the cable gets pulled tight.
    private static final double TURRET_LIMIT_DEG = 180.0;

    // Ends of the sweep, as servo positions (worked out from the settings above)
    private static final double SERVO_MIN_POS = Math.max(0.0, SERVO_START_POS - TURRET_LIMIT_DEG / SERVO_RANGE_DEG);
    private static final double SERVO_MAX_POS = Math.min(1.0, SERVO_START_POS + TURRET_LIMIT_DEG / SERVO_RANGE_DEG);

    // true: a higher servo position turns the camera to the right (seen from behind the camera).
    // false on the turret, because the servo gear and the turret gear turn opposite ways.
    private static final boolean HIGHER_POSITION_TURNS_RIGHT = false;

    // =========================
    // Section 1: search
    // =========================
    // Turret sweep speed. At 60, a sweep from one turret limit to the other (360 degrees) takes
    // 6 seconds. Slower = less motion blur: lower it if the camera sweeps past a tag without seeing it.
    private static final double SEARCH_SPEED_DEG_PER_SEC = 60.0;

    // =========================
    // Sections 2 and 3: align and stay locked
    // =========================
    // How hard the servo chases the tag: turn speed (deg/sec) = TRACK_GAIN * tx (deg).
    // Higher follows a moving tag more closely. Too high and the camera swings back and forth
    // across the tag. A slow Limelight pipeline (high resolution, low fps) needs a lower gain.
    private static final double TRACK_GAIN = 5.0;

    // tx this close to zero counts as zero. A servo cannot hold exactly 0.00 degrees.
    // If the servo twitches while locked, or Section 2 never hands over to Section 3, raise this
    // to 1.0: the 5-turn servo's smallest step is about 1.2 degrees of turret (its 4 us deadband).
    private static final double ON_TARGET_DEG = 0.5;

    // Section 2 hands over to Section 3 once tx has stayed at zero for this long
    private static final double LOCK_CONFIRM_SEC = 0.25;

    // Tag out of sight this long: give up and go back to Section 1. Shorter gaps (blur,
    // something passing in front of the tag) just make the servo wait where it is.
    private static final double LOST_TIMEOUT_SEC = 0.5;

    // Longest time step used for one loop, so one slow loop cannot throw the servo a long way
    private static final double MAX_LOOP_SEC = 0.1;

    // =========================
    // RGB indicator light: the color for each section (any color from RgbIndicatorLight)
    // =========================
    private static final double LIGHT_NO_DATA   = RgbIndicatorLight.OFF;     // Limelight not sending data
    private static final double LIGHT_SEARCHING = RgbIndicatorLight.RED;     // Section 1: looking for a tag
    private static final double LIGHT_ALIGNING  = RgbIndicatorLight.YELLOW;  // Section 2: centering on the tag
    private static final double LIGHT_LOCKED    = RgbIndicatorLight.GREEN;   // Section 3: locked on the tag

    private static final int NO_TAG = -1;

    private enum Section { SEARCH, ALIGN, LOCKED }

    private Limelight3A limelight;
    private Servo camServo;
    private Servo light;                              // RGB indicator light, or null if not configured
    private double lightShowing = RgbIndicatorLight.OFF;   // the color last sent to the light

    private Section section = Section.SEARCH;
    private double servoPosition = SERVO_START_POS;   // where the servo is being told to go
    private int searchDirection = +1;                 // +1: servo position going up, -1: going down
    private int followedTagId = NO_TAG;               // the tag (35 or 36) Sections 2 and 3 follow

    // What the camera sees on this loop
    private boolean limelightHasData;
    private LLResultTypes.FiducialResult tag;         // the target tag, or null if it is not in view
    private double lastTx;                            // tx the last time the tag was in view

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime sinceTagSeen = new ElapsedTime();
    private final ElapsedTime onTargetTimer = new ElapsedTime();   // how long tx has stayed at zero

    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        camServo = hardwareMap.get(Servo.class, CAM_SERVO_NAME);

        // A servo cannot report where it is, so send it to a known position to start from
        camServo.setPosition(servoPosition);

        // The light is optional: tryGet returns null, instead of stopping with an error, if there
        // is no "rgbLight" in the Robot Configuration. It stays off until Play.
        light = hardwareMap.tryGet(Servo.class, LIGHT_NAME);
        setLight(RgbIndicatorLight.OFF);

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

        telemetry.addData("Status", "Ready. Press Play to search for AprilTag %s", targetIdsText());
        telemetry.addData("Light", lightText());
        telemetry.update();

        waitForStart();
        loopTimer.reset();

        while (opModeIsActive()) {
            // Seconds since the last loop, so servo speeds do not depend on how fast the loop runs
            double dt = Math.min(loopTimer.seconds(), MAX_LOOP_SEC);
            loopTimer.reset();

            lookForTag();

            switch (section) {
                case SEARCH: section1Search(dt); break;
                case ALIGN:  section2Align(dt);  break;
                case LOCKED: section3Locked(dt); break;
            }

            camServo.setPosition(servoPosition);
            setLight(lightColor());
            showTelemetry();
        }

        setLight(RgbIndicatorLight.OFF);
        limelight.stop();
    }

    // =====================================================================================
    // SECTION 1 - SEARCH
    // The servo slowly sweeps the camera until it sees AprilTag 35 or 36.
    // =====================================================================================
    private void section1Search(double dt) {
        if (tag != null) {
            // Found one. Remember which, so Sections 2 and 3 stay on this tag.
            followedTagId = tag.getFiducialId();
            onTargetTimer.reset();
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
    // SECTION 2 - ALIGN
    // The servo constantly adjusts its position to make tx = zero degrees.
    // =====================================================================================
    private void section2Align(double dt) {
        if (tagIsLost()) {
            goBackToSearch();
            return;
        }
        if (tag == null) {
            // Out of sight for a moment: hold still, and start the on-target count over
            onTargetTimer.reset();
            return;
        }

        double tx = tag.getTargetXDegrees();
        turnToward(tx, dt);

        // Locked once tx has stayed at zero for LOCK_CONFIRM_SEC without a break
        if (Math.abs(tx) > ON_TARGET_DEG) onTargetTimer.reset();
        if (onTargetTimer.seconds() >= LOCK_CONFIRM_SEC) section = Section.LOCKED;
    }

    // =====================================================================================
    // SECTION 3 - LOCKED
    // The target is locked. If any movement occurs, the servo keeps the camera on target.
    // =====================================================================================
    private void section3Locked(double dt) {
        if (tagIsLost()) {
            goBackToSearch();
            return;
        }
        if (tag == null) return;   // out of sight for a moment: hold still

        // tx only leaves zero when the tag or the robot moves. Turn the camera to follow.
        double tx = tag.getTargetXDegrees();
        if (Math.abs(tx) > ON_TARGET_DEG) turnToward(tx, dt);
    }

    // =====================================================================================
    // Shared by the sections
    // =====================================================================================

    /** Reads the newest Limelight result and picks out the tag the current section wants. */
    private void lookForTag() {
        LLResult result = limelight.getLatestResult();
        limelightHasData = result != null && result.getStaleness() <= MAX_RESULT_AGE_MS;

        tag = limelightHasData ? findTag(result.getFiducialResults()) : null;
        if (tag != null) {
            lastTx = tag.getTargetXDegrees();
            sinceTagSeen.reset();
        }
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
     * Section 1 wants tag 35 or 36. Sections 2 and 3 want only the tag they are following,
     * so the camera does not jump between tags when both are in view.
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

    /** Back to Section 1, sweeping first toward the side where the tag was last seen. */
    private void goBackToSearch() {
        boolean lastSeenOnRight = lastTx > 0;
        searchDirection = (lastSeenOnRight == HIGHER_POSITION_TURNS_RIGHT) ? +1 : -1;
        followedTagId = NO_TAG;
        section = Section.SEARCH;
    }

    private void showTelemetry() {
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
            telemetry.addData("tx", txText(tag.getTargetXDegrees()));
        }

        telemetry.addData("Turret", turretText());
        telemetry.addData("Light", lightText());
        telemetry.update();
    }

    /** Where the turret points, worked out from the servo position: "62 deg left (servo 0.612)". */
    private String turretText() {
        double degreesRight = (servoPosition - SERVO_START_POS) * SERVO_RANGE_DEG;
        if (!HIGHER_POSITION_TURNS_RIGHT) degreesRight = -degreesRight;

        String where = Math.abs(degreesRight) < 0.5 ? "straight ahead"
                : String.format("%.0f deg %s", Math.abs(degreesRight), degreesRight > 0 ? "right" : "left");
        boolean atLimit = servoPosition <= SERVO_MIN_POS || servoPosition >= SERVO_MAX_POS;
        return String.format("%s%s (servo %.3f)", where, atLimit ? ", at the limit" : "", servoPosition);
    }

    private static String txText(double txDegrees) {
        if (Math.abs(txDegrees) < 0.05) return "0.0 deg (centered)";
        return String.format("%.1f deg %s of center", Math.abs(txDegrees), txDegrees > 0 ? "right" : "left");
    }

    /** "35 or 36" */
    private static String targetIdsText() {
        StringBuilder ids = new StringBuilder();
        for (int targetId : TARGET_TAG_IDS) {
            if (ids.length() > 0) ids.append(" or ");
            ids.append(targetId);
        }
        return ids.toString();
    }
}
