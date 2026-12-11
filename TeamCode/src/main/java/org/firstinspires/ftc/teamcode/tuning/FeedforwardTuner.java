package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Profiles;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.TimeProfile;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;

import java.util.Locale;

/**
 * Tuning step 7 (Feedforward Tuner): adds kA and fine-tunes kV, using the gamepad and the Driver
 * Hub screen instead of FTC Dashboard graphs.
 *
 * The robot drives between the start (x = 0) and the far end (x = DISTANCE), over and over. Its
 * forward speed uses feedforward only (no correction), because that's what this step measures.
 * To keep it under control:
 *   - while it drives, it holds its heading and stays on its line (no sideways drift),
 *   - between trips it only straightens up; each trip is planned from wherever the robot is to the
 *     correct end, so a "back" trip always drives back,
 *   - it stops, says why, and waits for B if it gets too far off, or if the Pinpoint isn't seeing
 *     the robot move the way it should.
 * After each trip the screen shows how far the robot's speed was from the plan while speeding up
 * (fixed with kA) and at top speed (fixed with kV), and how far the Pinpoint says it went.
 *
 * Gamepad 1: D-pad UP/DOWN = kA up/down, D-pad RIGHT/LEFT = kV up/down,
 *            Y = pause and drive by hand, B = straighten up and keep going.
 * Changes last until the robot restarts: write the final kV and kA into MecanumDrive.java.
 */
public final class FeedforwardTuner extends LinearOpMode {
    /** Length of a full trip, inches. With the limits below it needs about 6 ft of clear floor. */
    public static double DISTANCE = 48;
    /**
     * Top speed for this test (in/s) and how fast it speeds up and slows down (in/s per second).
     * Lower than the robot's path limits (maxWheelVel 50) so the test is calmer and fits in less
     * space. kV and kA tuned here still work at full speed.
     */
    public static double MAX_SPEED = 30;
    public static double MAX_ACCEL = 30;
    /** A speed error smaller than this (in/s) counts as OK. */
    public static double OK_ERROR = 1.0;

    /** Steering hold while driving: motor power per inch of sideways drift, and per radian of turn. */
    public static double SIDEWAYS_HOLD = 0.06;
    public static double HEADING_HOLD = 1.2;
    /** Most power the steering hold and the straightening up may use. */
    public static double MAX_CORRECTION_POWER = 0.3;
    /**
     * A trip stops if the robot gets this far off its line (in), turns this much (degrees), or rolls
     * this far past either end (in).
     */
    public static double MAX_OFF_LINE = 8;
    public static double MAX_TURN_DEG = 20;
    public static double MAX_OVERSHOOT = 10;
    /** A trip shorter than this (in) isn't worth driving; the robot goes the other way instead. */
    public static double MIN_TRIP = 6;

    private enum State { STRAIGHTEN, TRIP, SETTLE, STOPPED, MANUAL }

    @Override
    public void runOpMode() {
        MecanumDrive.Params params = MecanumDrive.PARAMS;
        if (params.kV == 0) {
            throw new RuntimeException("Not tuned yet: do step 4 first (kV in MecanumDrive is still 0).");
        }

        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        GoBildaPinpointDriver pinpoint = ((PinpointLocalizer) drive.localizer).driver;
        double topSpeed = Math.min(MAX_SPEED, params.maxWheelVel);
        double minAccel = Math.max(-MAX_ACCEL, params.minProfileAccel);
        double maxAccel = Math.min(MAX_ACCEL, params.maxProfileAccel);
        // Strafing needs more power than driving forward for the same speed (step 5).
        double strafeBoost = params.inPerTick / params.lateralInPerTick;

        telemetry.addLine("Step 7: Feedforward Tuner (kA, and fine-tunes kV)");
        telemetry.addLine(String.format(Locale.US,
                "The robot drives forward %.0f in and back (up to %.0f in/s), over and over. Clear 6 ft in front.",
                DISTANCE, topSpeed));
        telemetry.addLine("D-pad UP/DOWN = kA, RIGHT/LEFT = kV. Y = pause, B = keep going.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        State state = State.STRAIGHTEN;
        boolean forward = true;           // direction of the current (or next) trip
        double stateStart = now();
        TimeProfile plan = null;
        double planPeak = 0, planDistance = 0, tripStartX = 0;
        double accelSum = 0, topSum = 0;
        int accelCount = 0, topCount = 0;
        double notReadySince = -1;
        String accelLine = "Speeding up: (first trip running)";
        String topLine = "Top speed: (first trip running)";
        String distanceLine = "";
        String stopReason = "";
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;

        while (opModeIsActive()) {
            // Gamepad adjustments (once per press).
            if (gamepad1.dpad_up && !lastUp) params.kA = params.kA == 0 ? 0.00001 : params.kA * 2;
            if (gamepad1.dpad_down && !lastDown) params.kA = params.kA / 2 < 0.000001 ? 0 : params.kA / 2;
            if (gamepad1.dpad_right && !lastRight) params.kV *= 1.02;
            if (gamepad1.dpad_left && !lastLeft) params.kV /= 1.02;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastRight = gamepad1.dpad_right;
            lastLeft = gamepad1.dpad_left;

            PoseVelocity2d velocity = drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            double x = pose.position.x, y = pose.position.y;
            double heading = pose.heading.toDouble();
            double voltage = drive.voltageSensor.getVoltage();

            if (gamepad1.y) {
                state = State.MANUAL;
            }
            if ((state == State.STOPPED || state == State.MANUAL) && gamepad1.b) {
                // Straighten up, then head for whichever end is farther away.
                forward = x < DISTANCE / 2;
                state = State.STRAIGHTEN;
                stateStart = now();
            }

            double forwardPower = 0;
            // Steering hold: stay on the line y = 0, facing heading 0 (robot-relative powers).
            double sidewaysPower = clip(SIDEWAYS_HOLD * Math.cos(heading) * -y);
            double turnPower = clip(HEADING_HOLD * -heading);

            switch (state) {
                case STRAIGHTEN: {
                    // Face forward and get back on the line, without driving forward or back.
                    double left = Math.cos(heading) * -y;
                    double push = params.kS / voltage * strafeBoost * Math.min(1, Math.abs(left) / 2);
                    sidewaysPower = clip(Math.signum(left) * push + SIDEWAYS_HOLD * left);
                    boolean straight = Math.abs(y) < 1.5 && Math.abs(Math.toDegrees(heading)) < 3
                            && Math.abs(velocity.linearVel.x) < 2 && Math.abs(velocity.linearVel.y) < 2;
                    if (straight || now() - stateStart > 3) {
                        // Plan the trip from here to the correct end.
                        if (forward && DISTANCE - x < MIN_TRIP) forward = false;
                        else if (!forward && x < MIN_TRIP) forward = true;
                        planDistance = Math.min(forward ? DISTANCE - x : x, DISTANCE + MAX_OVERSHOOT);
                        plan = new TimeProfile(Profiles.constantProfile(
                                planDistance, 0.0, topSpeed, minAccel, maxAccel).baseProfile);
                        planPeak = 0;
                        for (double t = 0; t <= plan.duration; t += 0.01) {
                            planPeak = Math.max(planPeak, plan.get(t).get(1));
                        }
                        tripStartX = x;
                        accelSum = topSum = 0;
                        accelCount = topCount = 0;
                        state = State.TRIP;
                        stateStart = now();
                    }
                    break;
                }
                case TRIP: {
                    double direction = forward ? 1 : -1;
                    double moved = direction * (x - tripStartX);   // + = toward this trip's end
                    double t = now() - stateStart;
                    DualNum<Time> target = plan.get(Math.min(t, plan.duration)); // [distance, speed, accel]

                    // Is the Pinpoint seeing the robot move the way it should?
                    if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
                        if (notReadySince < 0) notReadySince = now();
                    } else {
                        notReadySince = -1;
                    }
                    stopReason = offLineReason(x, y, heading);
                    if (stopReason == null && notReadySince >= 0 && now() - notReadySince > 0.3) {
                        stopReason = "can't be tracked: the Pinpoint reports " + pinpoint.getDeviceStatus()
                                + ". Check its cables";
                    }
                    if (stopReason == null && moved < -3) {
                        stopReason = String.format(Locale.US, "moved the wrong way (%s planned) according to the "
                                + "Pinpoint. Check steps 1 and 2", forward ? "forward" : "back");
                    }
                    if (stopReason == null && t > 1 && target.get(0) > 10 && moved < 2) {
                        stopReason = String.format(Locale.US, "isn't moving according to the Pinpoint (planned "
                                + "%.0f in so far, measured %.1f in). Check the pod cables and step 2b",
                                target.get(0), moved);
                    }
                    if (stopReason != null) {
                        state = State.STOPPED;
                        sidewaysPower = 0;
                        turnPower = 0;
                        break;
                    }

                    if (t > plan.duration) {
                        accelLine = describe("Speeding up", accelSum, accelCount, "UP (more kA)", "DOWN (less kA)");
                        topLine = describe("Top speed", topSum, topCount, "RIGHT (more kV)", "LEFT (less kV)");
                        distanceLine = String.format(Locale.US, "Trip %s: planned %.1f in, Pinpoint measured %.1f in",
                                forward ? "forward" : "back", planDistance, moved);
                        forward = !forward;
                        state = State.SETTLE;
                        stateStart = now();
                        break;
                    }

                    double plannedSpeed = target.get(1), plannedAccel = target.get(2);
                    MotorFeedforward feedforward = new MotorFeedforward(params.kS,
                            params.kV / params.inPerTick, params.kA / params.inPerTick);
                    forwardPower = feedforward.compute(direction * plannedSpeed, direction * plannedAccel) / voltage;

                    double error = direction * velocity.linearVel.x - plannedSpeed; // + = faster than planned
                    if (plannedAccel > 0 && plannedSpeed > 5) {
                        accelSum += error;
                        accelCount++;
                    }
                    if (plannedSpeed >= 0.85 * planPeak) {
                        topSum += error;
                        topCount++;
                    }
                    break;
                }
                case SETTLE:
                    // Let the robot come to a stop before straightening up for the next trip.
                    if (now() - stateStart > 0.4) {
                        state = State.STRAIGHTEN;
                        stateStart = now();
                    }
                    break;
                case STOPPED:
                    sidewaysPower = 0;
                    turnPower = 0;
                    break;
                case MANUAL:
                    forwardPower = -gamepad1.left_stick_y;
                    sidewaysPower = -gamepad1.left_stick_x;
                    turnPower = -gamepad1.right_stick_x;
                    break;
            }

            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forwardPower, sidewaysPower), turnPower));

            switch (state) {
                case STOPPED:
                    telemetry.addLine("STOPPED: the robot " + stopReason + ".");
                    telemetry.addLine("Press B: it straightens up and keeps going.");
                    break;
                case MANUAL:
                    telemetry.addLine("PAUSED: drive it by hand. Press B to keep going.");
                    break;
                case SETTLE:
                case STRAIGHTEN:
                    telemetry.addLine("Straightening up before the next trip (" + (forward ? "forward" : "back") + ")...");
                    break;
                default:
                    telemetry.addLine(String.format(Locale.US, "Trip: %s %.0f in. Y = pause.",
                            forward ? "forward" : "back", planDistance));
            }
            telemetry.addLine(String.format(Locale.US, "kA = %.7f   (D-pad UP/DOWN)", params.kA));
            telemetry.addLine(String.format(Locale.US, "kV = %.7f   (D-pad RIGHT/LEFT)", params.kV));
            telemetry.addLine("Last trip:");
            telemetry.addLine("  " + accelLine);
            telemetry.addLine("  " + topLine);
            if (!distanceLine.isEmpty()) {
                telemetry.addLine("  " + distanceLine);
            }
            telemetry.addLine(String.format(Locale.US, "Robot at x %.1f in, y %.1f in, heading %.0f deg (start = 0, 0, 0)",
                    x, y, Math.toDegrees(heading)));
            telemetry.addLine("When both speed lines say OK, write kV and kA in MecanumDrive.java.");
            telemetry.update();
        }
    }

    /** Why the robot is too far off to keep going, or null if it's fine. */
    private static String offLineReason(double x, double y, double heading) {
        if (Math.abs(y) > MAX_OFF_LINE) {
            return String.format(Locale.US, "drifted %.1f in sideways (limit %.0f)", Math.abs(y), MAX_OFF_LINE);
        }
        if (Math.abs(Math.toDegrees(heading)) > MAX_TURN_DEG) {
            return String.format(Locale.US, "turned %.0f deg (limit %.0f)", Math.abs(Math.toDegrees(heading)), MAX_TURN_DEG);
        }
        if (x > DISTANCE + MAX_OVERSHOOT) {
            return String.format(Locale.US, "rolled %.1f in past the far end (limit %.0f): it's faster than planned, "
                    + "so press D-pad LEFT (less kV) a few times", x - DISTANCE, MAX_OVERSHOOT);
        }
        if (x < -MAX_OVERSHOOT) {
            return String.format(Locale.US, "rolled %.1f in past the start (limit %.0f): it's faster than planned, "
                    + "so press D-pad LEFT (less kV) a few times", -x, MAX_OVERSHOOT);
        }
        return null;
    }

    private static double clip(double power) {
        return Math.max(-MAX_CORRECTION_POWER, Math.min(MAX_CORRECTION_POWER, power));
    }

    private static double now() {
        return System.nanoTime() / 1e9;
    }

    private static String describe(String phase, double sum, int count, String ifBehind, String ifAhead) {
        if (count == 0) {
            return phase + ": no data";
        }
        double error = sum / count;
        if (Math.abs(error) < OK_ERROR) {
            return String.format(Locale.US, "%s: %.1f in/s off -> OK", phase, Math.abs(error));
        }
        if (error < 0) {
            return String.format(Locale.US, "%s: %.1f in/s BEHIND -> press %s", phase, -error, ifBehind);
        }
        return String.format(Locale.US, "%s: %.1f in/s AHEAD -> press %s", phase, error, ifAhead);
    }
}
