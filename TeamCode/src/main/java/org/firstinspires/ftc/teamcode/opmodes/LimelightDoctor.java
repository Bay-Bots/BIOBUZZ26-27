// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/LimelightDoctor.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import java.util.List;
import java.util.Locale;

/**
 * LIMELIGHT DOCTOR: tells camera vs cable vs pipeline vs servo vs spin motor apart at the event.
 * Nothing moves until you touch a control. The top line is the diagnosis.
 *
 * CONTROLS (gamepad1)
 *   Left stick left/right   turn the turret (inside the TeleOp's travel, servo 0.320-0.972)
 *   D-pad left / right      nudge the turret one small step
 *   A                       turret to its start position (0.32)
 *   B                       turret to SERVO_POS_FACING_FRONT (0.5): the camera should look out the FRONT
 *                           (shooter side). If it doesn't, find the position that does and put it in
 *                           OB TeleOp Consolidated's SERVO_POS_FACING_FRONT.
 *   Y                       spin motor on / off at the chosen RPM     D-pad up / down: RPM +100 / -100
 *   X                       ask the Limelight to switch to pipeline 0 (in the background)
 *   LB                      restart the Limelight polling          RB: look for the Limelight at every address
 *
 * WHAT THE LINES MEAN
 *   Answer: ms since the Limelight last answered. Under 100: the USB link works.
 *   Result: the newest result even if old: age, pipeline, tags. "tags 0" with a fresh result = camera
 *           works but sees no AprilTag (aim it at a tag; check pipeline 0 is AprilTag 36h11).
 *   Looked at: what each address answered when it searched (the Limelight is normally 172.29.0.1).
 */
@TeleOp(name = "Limelight Doctor", group = "OB")
public class LimelightDoctor extends LinearOpMode {

    // The same names and turret settings as OB TeleOp Consolidated
    private static final double SERVO_RANGE_DEG = 1620.0 * 60.0 / 176.0;
    private static final double SERVO_START_POS = 0.32;
    private static final double SERVO_MIN_POS = SERVO_START_POS;
    private static final double SERVO_MAX_POS = Math.min(1.0, SERVO_START_POS + 360.0 / SERVO_RANGE_DEG);
    private static final boolean HIGHER_POSITION_TURNS_RIGHT = false;
    private static final double SERVO_POS_FACING_FRONT = 0.5;
    private static final double STICK_DEG_PER_SEC = 90.0;
    private static final double NUDGE = 0.005;
    private static final double TICKS_PER_REV = 28.0;

    private boolean lastY, lastX, lastLB, lastRB, lastUp, lastDown, lastLeft, lastRight;

    @Override
    public void runOpMode() {
        LimelightLink limelight = LimelightLink.create(hardwareMap, "limelight", 0);
        Servo camServo = hardwareMap.tryGet(Servo.class, "camServo");
        Servo light = hardwareMap.tryGet(Servo.class, "rgbLight");
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, "spinMotor");
        if (motor != null) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            ShooterRpmTable.applySpinPidf(motor);   // the shared speed control (USE_SPIN_PIDF)
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setPower(0.0);
        }
        telemetry.setMsTransmissionInterval(100);

        double servoPosition = Double.NaN;   // NaN: not commanded yet (nothing moves until asked)
        double rpm = ShooterRpmTable.DEFAULT_RPM;
        boolean spinning = false;
        double lastLoopSec = getRuntime();

        while (!isStopRequested()) {
            double now = getRuntime();
            double dt = Math.min(now - lastLoopSec, 0.1);
            lastLoopSec = now;
            limelight.read();

            if (opModeIsActive()) {
                // ---- turret ----
                double stick = -gamepad1.left_stick_x;   // + = left
                if (Math.abs(stick) > 0.1 || gamepad1.a || gamepad1.b
                        || pressed(gamepad1.dpad_left, lastLeft) || pressed(gamepad1.dpad_right, lastRight)) {
                    if (Double.isNaN(servoPosition)) servoPosition = SERVO_START_POS;
                }
                if (!Double.isNaN(servoPosition)) {
                    double leftChange = 0.0;
                    if (Math.abs(stick) > 0.1) leftChange += stick * STICK_DEG_PER_SEC * dt / SERVO_RANGE_DEG;
                    if (pressed(gamepad1.dpad_left, lastLeft)) leftChange += NUDGE;
                    if (pressed(gamepad1.dpad_right, lastRight)) leftChange -= NUDGE;
                    servoPosition += HIGHER_POSITION_TURNS_RIGHT ? -leftChange : leftChange;
                    if (gamepad1.a) servoPosition = SERVO_START_POS;
                    if (gamepad1.b) servoPosition = SERVO_POS_FACING_FRONT;
                    servoPosition = Range.clip(servoPosition, SERVO_MIN_POS, SERVO_MAX_POS);
                    if (camServo != null) camServo.setPosition(servoPosition);
                }
                // ---- spin motor ----
                if (pressed(gamepad1.y, lastY)) spinning = !spinning;
                if (pressed(gamepad1.dpad_up, lastUp)) rpm = Math.min(rpm + 100, 6000);
                if (pressed(gamepad1.dpad_down, lastDown)) rpm = Math.max(rpm - 100, 0);
                if (motor != null) {
                    if (spinning) motor.setVelocity(rpm * TICKS_PER_REV / 60.0);
                    else motor.setPower(0.0);
                }
                // ---- Limelight actions (all return at once) ----
                if (pressed(gamepad1.x, lastX)) limelight.switchPipelineNow();
                if (pressed(gamepad1.left_bumper, lastLB)) limelight.restartPolling();
                if (pressed(gamepad1.right_bumper, lastRB)) limelight.probeNow();
            }
            lastY = gamepad1.y; lastX = gamepad1.x; lastLB = gamepad1.left_bumper; lastRB = gamepad1.right_bumper;
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right;

            // Light: off = no data, red = data but no tags, green = tags
            if (light != null) {
                LimelightLink.State state = limelight.state();
                light.setPosition(state == LimelightLink.State.TAGS ? RgbIndicatorLight.GREEN
                        : (state == LimelightLink.State.NO_TAGS || state == LimelightLink.State.WRONG_PIPELINE)
                        ? RgbIndicatorLight.RED : RgbIndicatorLight.OFF);
            }

            // ---- telemetry ----
            telemetry.addLine(">> " + diagnosis(limelight, camServo, motor));
            telemetry.addData("Status", limelight.statusText());
            telemetry.addData("Device", "%s, config address %s%s", limelight.foundAs(), limelight.configuredAddress(),
                    limelight.directAddress() == null ? "" : ", READING DIRECTLY at " + limelight.directAddress());
            long answer = limelight.msSinceAnswer();
            telemetry.addData("Answer", "%s | SDK polling %s | restarts %d | searches %d | pipeline asks %d",
                    answer > 1_000_000_000L ? "never" : answer + " ms ago", limelight.sdkPolling() ? "ON" : "OFF",
                    limelight.sdkRestarts(), limelight.probes(), limelight.pipelineRequests());
            telemetry.addData("Result", resultText(limelight.latestAny(), limelight.wantedPipeline()));
            if (!limelight.probeReport().isEmpty()) telemetry.addData("Looked at", limelight.probeReport());
            if (!limelight.lastErrors().isEmpty()) telemetry.addData("Last error", limelight.lastErrors());

            if (camServo == null) {
                telemetry.addData("Turret", "NO \"camServo\" IN THE ROBOT CONFIGURATION");
            } else if (Double.isNaN(servoPosition)) {
                telemetry.addData("Turret", "not moved yet (left stick / A / B / D-pad to move it)");
            } else {
                double leftOfFront = (servoPosition - SERVO_POS_FACING_FRONT) * SERVO_RANGE_DEG
                        * (HIGHER_POSITION_TURNS_RIGHT ? -1 : 1);
                telemetry.addData("Turret", "servo %.3f = %.0f deg from start | camera %.0f deg %s of the front"
                                + " (if %.2f faces the front)", servoPosition,
                        (servoPosition - SERVO_START_POS) * SERVO_RANGE_DEG, Math.abs(leftOfFront),
                        leftOfFront >= 0 ? "left" : "right", SERVO_POS_FACING_FRONT);
            }
            if (motor == null) {
                telemetry.addData("Spin motor", "NO \"spinMotor\" IN THE ROBOT CONFIGURATION");
            } else {
                double actual = motor.getVelocity() * 60.0 / TICKS_PER_REV;
                telemetry.addData("Spin motor", "%s at %.0f RPM, actual %.0f RPM%s (Y on/off, D-pad up/down)",
                        spinning ? "ON" : "OFF", rpm, actual,
                        spinning && Math.abs(actual - rpm) <= 100 ? " AT SPEED" : "");
            }
            telemetry.addLine("Left stick turret | A start | B front | Y spin | X pipeline 0 | LB restart | RB search");
            telemetry.update();
            sleep(20);
        }

        if (motor != null) motor.setPower(0.0);
        if (light != null) light.setPosition(RgbIndicatorLight.OFF);
        limelight.stop();
    }

    private static boolean pressed(boolean now, boolean last) {
        return now && !last;
    }

    /** One line: what is wrong and what to do. */
    private static String diagnosis(LimelightLink link, Servo camServo, DcMotorEx motor) {
        if (camServo == null || motor == null) {
            return "ROBOT CONFIGURATION is missing " + (camServo == null ? "\"camServo\" " : "")
                    + (motor == null ? "\"spinMotor\"" : "");
        }
        switch (link.state()) {
            case NOT_CONFIGURED:
                return "NO LIMELIGHT IN THE ROBOT CONFIGURATION: Configure Robot > Edit > Scan, name it \"limelight\"";
            case TAGS:
                return "CAMERA, CABLE AND PIPELINE OK (tags seen). If the TeleOp turret still doesn't follow,"
                        + " move it here with the left stick to test the servo";
            case NO_TAGS:
                return "DATA OK, NO TAGS: turn the turret toward the tags (left stick). Still none: check pipeline 0"
                        + " is AprilTag (36h11) on the Limelight web page (port 5801)";
            case WRONG_PIPELINE:
                return "DATA FROM PIPELINE " + link.lastPipelineSeen() + ", not 0: press X; if it comes back, set the"
                        + " default pipeline to 0 on the web page";
            case ANSWERS_NO_RESULTS:
                return "LIMELIGHT ANSWERS BUT SENDS NO USABLE RESULTS: check its pipeline on the web page (port 5801)";
            default:
                if (link.directAddress() != null) return "READING IT DIRECTLY, waiting for its first result";
                return link.probes() == 0
                        ? "NO ANSWER YET: waiting (the Limelight takes ~30 s to boot after power-on). RB searches now"
                        : "NOTHING ANSWERS: USB cable (Control Hub USB 3.0 port, try another cable), Limelight power"
                        + " (its light), or it is still booting";
        }
    }

    /** The newest result, even if old. */
    private static String resultText(LLResult result, int wantedPipeline) {
        if (result == null) return "none yet";
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        StringBuilder ids = new StringBuilder();
        if (tags != null) {
            for (LLResultTypes.FiducialResult tag : tags) {
                if (ids.length() > 0) ids.append(",");
                ids.append(tag.getFiducialId());
            }
        }
        String text = String.format(Locale.US, "age %d ms | pipeline %d%s (%s) | tags %d%s",
                result.getStaleness(), result.getPipelineIndex(),
                result.getPipelineIndex() == wantedPipeline ? "" : " (WANT " + wantedPipeline + ")",
                result.getPipelineType(), tags == null ? 0 : tags.size(), ids.length() > 0 ? " [" + ids + "]" : "");
        if (tags != null && !tags.isEmpty()) {
            LLResultTypes.FiducialResult first = tags.get(0);
            text += String.format(Locale.US, " | tag %d tx %.1f ty %.1f area %.2f", first.getFiducialId(),
                    first.getTargetXDegrees(), first.getTargetYDegrees(), first.getTargetArea());
        }
        return text;
    }
}
