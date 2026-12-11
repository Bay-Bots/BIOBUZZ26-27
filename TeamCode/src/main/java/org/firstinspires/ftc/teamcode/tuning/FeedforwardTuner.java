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
 * The robot drives forward and back DISTANCE inches using feedforward only (no correction), like
 * Road Runner's ManualFeedforwardTuner. After each trip the screen says how far the robot's speed
 * was from the planned speed while speeding up (fixed with kA) and near top speed (fixed with kV).
 *
 * Gamepad 1: D-pad UP/DOWN = kA up/down, D-pad RIGHT/LEFT = kV up/down,
 *            Y = pause and drive by hand, B = resume.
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

    @Override
    public void runOpMode() {
        MecanumDrive.Params params = MecanumDrive.PARAMS;
        if (params.kV == 0) {
            throw new RuntimeException("Not tuned yet: do step 4 first (kV in MecanumDrive is still 0).");
        }

        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        TimeProfile profile = new TimeProfile(Profiles.constantProfile(DISTANCE, 0.0,
                Math.min(MAX_SPEED, params.maxWheelVel),
                Math.max(-MAX_ACCEL, params.minProfileAccel),
                Math.min(MAX_ACCEL, params.maxProfileAccel)).baseProfile);
        double peakSpeed = 0;
        for (double t = 0; t <= profile.duration; t += 0.01) {
            peakSpeed = Math.max(peakSpeed, profile.get(t).get(1));
        }

        telemetry.addLine("Step 7: Feedforward Tuner (kA, and fine-tunes kV)");
        telemetry.addLine(String.format(Locale.US,
                "The robot drives forward and back %.0f in (up to %.0f in/s), over and over. Clear 6 ft in front.",
                DISTANCE, Math.min(MAX_SPEED, params.maxWheelVel)));
        telemetry.addLine("D-pad UP/DOWN = kA, RIGHT/LEFT = kV. Y = pause, B = resume.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        boolean tuning = true;
        boolean forward = true;
        double tripStart = now();
        double accelSum = 0, topSum = 0;
        int accelCount = 0, topCount = 0;
        String accelLine = "Speeding up: (first trip running)";
        String topLine = "Top speed: (first trip running)";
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

            if (tuning) {
                if (gamepad1.y) {
                    tuning = false;
                }

                double t = now() - tripStart;
                if (t > profile.duration) {
                    accelLine = describe("Speeding up", accelSum, accelCount, "UP (more kA)", "DOWN (less kA)");
                    topLine = describe("Top speed", topSum, topCount, "RIGHT (more kV)", "LEFT (less kV)");
                    accelSum = topSum = 0;
                    accelCount = topCount = 0;
                    forward = !forward;
                    tripStart = now();
                    t = 0;
                }

                DualNum<Time> plan = profile.get(t); // [distance, speed, acceleration]
                double plannedSpeed = plan.get(1), plannedAccel = plan.get(2);
                double direction = forward ? 1 : -1;
                MotorFeedforward feedforward = new MotorFeedforward(params.kS,
                        params.kV / params.inPerTick, params.kA / params.inPerTick);
                double power = feedforward.compute(direction * plannedSpeed, direction * plannedAccel)
                        / drive.voltageSensor.getVoltage();
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(power, 0), 0));

                double error = direction * velocity.linearVel.x - plannedSpeed; // + = faster than planned
                if (plannedAccel > 0 && plannedSpeed > 5) {
                    accelSum += error;
                    accelCount++;
                }
                if (plannedSpeed >= 0.85 * peakSpeed) {
                    topSum += error;
                    topCount++;
                }
            } else {
                if (gamepad1.b) {
                    tuning = true;
                    forward = true;
                    tripStart = now();
                    accelSum = topSum = 0;
                    accelCount = topCount = 0;
                }
                drive.setDrivePowers(new PoseVelocity2d(
                        new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x),
                        -gamepad1.right_stick_x));
            }

            telemetry.addLine(tuning ? "Running. Y = pause and drive by hand."
                    : "PAUSED: drive back to the start, then press B.");
            telemetry.addLine(String.format(Locale.US, "kA = %.7f   (D-pad UP/DOWN)", params.kA));
            telemetry.addLine(String.format(Locale.US, "kV = %.7f   (D-pad RIGHT/LEFT)", params.kV));
            telemetry.addLine("Last trip:");
            telemetry.addLine("  " + accelLine);
            telemetry.addLine("  " + topLine);
            telemetry.addLine("When both say OK, write kV and kA in MecanumDrive.java.");
            telemetry.update();
        }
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
