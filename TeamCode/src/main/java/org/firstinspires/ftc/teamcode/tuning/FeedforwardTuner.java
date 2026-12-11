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

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Locale;

/**
 * Tuning step 7 (Feedforward Tuner): adds kA and fine-tunes kV, using the gamepad and the Driver
 * Hub screen instead of FTC Dashboard graphs.
 *
 * The robot drives forward and back DISTANCE inches. Its forward speed uses feedforward only (no
 * correction), because that's what this step measures. To keep it under control:
 *   - it holds its heading and stays on its line (no sideways drift) while it drives,
 *   - between trips it drives back to the exact start point of the next trip,
 *   - if it still gets too far off its line, it stops and waits for you.
 * After each trip the screen says how far the robot's speed was from the planned speed while
 * speeding up (fixed with kA) and at top speed (fixed with kV).
 *
 * Gamepad 1: D-pad UP/DOWN = kA up/down, D-pad RIGHT/LEFT = kV up/down,
 *            Y = pause and drive by hand, B = start again from where the robot is.
 * Changes last until the robot restarts: write the final kV and kA into MecanumDrive.java.
 */
public final class FeedforwardTuner extends LinearOpMode {
    /** Length of each trip, inches. With the limits below it needs about 6 ft of clear floor. */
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

    /** Steering hold: motor power per inch of sideways drift, and per radian of turn. */
    public static double SIDEWAYS_HOLD = 0.04;
    public static double HEADING_HOLD = 1.2;
    /** Most power the steering hold and the return-to-start may use. */
    public static double MAX_CORRECTION_POWER = 0.3;
    /** A trip stops if the robot gets this far off its line (in) or turns this much (degrees). */
    public static double MAX_OFF_LINE = 8;
    public static double MAX_TURN_DEG = 20;
    /** How close to the start point (in) the robot must get before the next trip. */
    public static double START_TOLERANCE = 1.0;

    private enum State { TRIP, SETTLE, RETURN, STOPPED, MANUAL }

    @Override
    public void runOpMode() {
        MecanumDrive.Params params = MecanumDrive.PARAMS;
        if (params.kV == 0) {
            throw new RuntimeException("Not tuned yet: do step 4 first (kV in MecanumDrive is still 0).");
        }

        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        double topSpeed = Math.min(MAX_SPEED, params.maxWheelVel);
        TimeProfile profile = new TimeProfile(Profiles.constantProfile(DISTANCE, 0.0, topSpeed,
                Math.max(-MAX_ACCEL, params.minProfileAccel),
                Math.min(MAX_ACCEL, params.maxProfileAccel)).baseProfile);
        double peakSpeed = 0;
        for (double t = 0; t <= profile.duration; t += 0.01) {
            peakSpeed = Math.max(peakSpeed, profile.get(t).get(1));
        }

        telemetry.addLine("Step 7: Feedforward Tuner (kA, and fine-tunes kV)");
        telemetry.addLine(String.format(Locale.US,
                "The robot drives forward and back %.0f in (up to %.0f in/s), over and over. Clear 6 ft in front.",
                DISTANCE, topSpeed));
        telemetry.addLine("D-pad UP/DOWN = kA, RIGHT/LEFT = kV. Y = pause, B = start again.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        State state = State.TRIP;
        boolean forward = true;           // direction of the current (or next) trip
        double stateStart = now();
        double accelSum = 0, topSum = 0;
        int accelCount = 0, topCount = 0;
        String accelLine = "Speeding up: (first trip running)";
        String topLine = "Top speed: (first trip running)";
        String notice = "";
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
            double heading = pose.heading.toDouble();
            double voltage = drive.voltageSensor.getVoltage();

            // Steering hold: stay on the line y = 0, facing heading 0.
            double sidewaysPower = clip(SIDEWAYS_HOLD * Math.cos(heading) * -pose.position.y);
            double turnPower = clip(HEADING_HOLD * -heading);
            boolean offLine = Math.abs(pose.position.y) > MAX_OFF_LINE
                    || Math.abs(Math.toDegrees(heading)) > MAX_TURN_DEG
                    || pose.position.x < -MAX_OFF_LINE || pose.position.x > DISTANCE + MAX_OFF_LINE;

            if (gamepad1.y && state != State.MANUAL) {
                state = State.MANUAL;
            }
            if (offLine && (state == State.TRIP || state == State.SETTLE || state == State.RETURN)) {
                state = State.STOPPED;
                notice = "STOPPED: the robot got too far off its line. Put it back at the start "
                        + "(facing the same way) and press B.";
            }

            double forwardPower = 0;
            switch (state) {
                case TRIP: {
                    double t = now() - stateStart;
                    if (t > profile.duration) {
                        accelLine = describe("Speeding up", accelSum, accelCount, "UP (more kA)", "DOWN (less kA)");
                        topLine = describe("Top speed", topSum, topCount, "RIGHT (more kV)", "LEFT (less kV)");
                        accelSum = topSum = 0;
                        accelCount = topCount = 0;
                        forward = !forward;
                        state = State.SETTLE;
                        stateStart = now();
                        break;
                    }

                    DualNum<Time> plan = profile.get(t); // [distance, speed, acceleration]
                    double plannedSpeed = plan.get(1), plannedAccel = plan.get(2);
                    double direction = forward ? 1 : -1;
                    MotorFeedforward feedforward = new MotorFeedforward(params.kS,
                            params.kV / params.inPerTick, params.kA / params.inPerTick);
                    forwardPower = feedforward.compute(direction * plannedSpeed, direction * plannedAccel) / voltage;

                    double error = direction * velocity.linearVel.x - plannedSpeed; // + = faster than planned
                    if (plannedAccel > 0 && plannedSpeed > 5) {
                        accelSum += error;
                        accelCount++;
                    }
                    if (plannedSpeed >= 0.85 * peakSpeed) {
                        topSum += error;
                        topCount++;
                    }
                    break;
                }
                case SETTLE:
                    // Let the robot come to a stop before lining up for the next trip.
                    if (now() - stateStart > 0.4) {
                        state = State.RETURN;
                        stateStart = now();
                    }
                    break;
                case RETURN: {
                    // Drive gently to the exact start point of the next trip.
                    double target = forward ? 0 : DISTANCE;
                    double error = Math.cos(heading) * (target - pose.position.x);
                    boolean there = Math.abs(error) < START_TOLERANCE && Math.abs(velocity.linearVel.x) < 2;
                    if (there || now() - stateStart > 4) {
                        state = State.TRIP;
                        stateStart = now();
                    } else {
                        // Just enough to get moving, fading out over the last 2 in so it doesn't jitter.
                        double push = params.kS / voltage * Math.min(1, Math.abs(error) / 2);
                        forwardPower = clip(Math.signum(error) * push + 0.03 * error);
                    }
                    break;
                }
                case STOPPED:
                    sidewaysPower = 0;
                    turnPower = 0;
                    if (gamepad1.b) {
                        startOver(drive);
                        forward = true;
                        accelSum = topSum = 0;
                        accelCount = topCount = 0;
                        notice = "";
                        state = State.TRIP;
                        stateStart = now();
                    }
                    break;
                case MANUAL:
                    forwardPower = -gamepad1.left_stick_y;
                    sidewaysPower = -gamepad1.left_stick_x;
                    turnPower = -gamepad1.right_stick_x;
                    if (gamepad1.b) {
                        startOver(drive);
                        forward = true;
                        accelSum = topSum = 0;
                        accelCount = topCount = 0;
                        notice = "";
                        state = State.TRIP;
                        stateStart = now();
                    }
                    break;
            }

            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forwardPower, sidewaysPower), turnPower));

            if (state == State.MANUAL) {
                telemetry.addLine("PAUSED: drive to the start, face forward, then press B.");
            } else if (state == State.STOPPED) {
                telemetry.addLine(notice);
            } else if (state == State.RETURN || state == State.SETTLE) {
                telemetry.addLine("Lining up for the next trip...");
            } else {
                telemetry.addLine(forward ? "Trip: forward. Y = pause." : "Trip: back. Y = pause.");
            }
            telemetry.addLine(String.format(Locale.US, "kA = %.7f   (D-pad UP/DOWN)", params.kA));
            telemetry.addLine(String.format(Locale.US, "kV = %.7f   (D-pad RIGHT/LEFT)", params.kV));
            telemetry.addLine("Last trip:");
            telemetry.addLine("  " + accelLine);
            telemetry.addLine("  " + topLine);
            telemetry.addLine("When both say OK, write kV and kA in MecanumDrive.java.");
            telemetry.update();
        }
    }

    /** Makes wherever the robot is now the start point, facing forward. */
    private static void startOver(MecanumDrive drive) {
        drive.localizer.setPose(new Pose2d(0, 0, 0));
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
