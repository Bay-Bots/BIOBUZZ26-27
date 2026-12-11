package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Locale;

/**
 * Tuning step 8 (Feedback Tuner): drives forward and back DISTANCE inches over and over,
 * correcting itself as it goes. Tune the gains with the gamepad while it runs; the Driver Hub
 * shows how far off the robot was after each trip. (No FTC Dashboard needed.)
 *
 * If all three gains are still 0, it starts them at STARTING_GAIN so the robot is under control
 * from the first trip. If the robot gets too far off its line, it stops and waits for B.
 *
 * Gamepad 1: D-pad UP/DOWN = pick a gain, D-pad RIGHT/LEFT = raise/lower it.
 * Changes last until the robot restarts: write the final gains into MecanumDrive.java.
 */
public final class ManualFeedbackTuner extends LinearOpMode {
    /** Length of each trip, inches. With the limits below it needs about 6 ft of clear floor. */
    public static double DISTANCE = 48;
    /**
     * Top speed for this test (in/s) and how fast it speeds up and slows down (in/s per second),
     * the same as step 7. Lower than the robot's path limits (maxWheelVel 50) so it fits in less space.
     */
    public static double MAX_SPEED = 30;
    public static double MAX_ACCEL = 30;
    public static double GAIN_STEP = 0.5;
    /** Used for all three gains when they're all still 0 in MecanumDrive. */
    public static double STARTING_GAIN = 2.0;
    /** A trip stops if the robot gets this far off its line (in) or turns this much (degrees). */
    public static double MAX_OFF_LINE = 8;
    public static double MAX_TURN_DEG = 20;

    private static final String[] GAIN_NAMES = {"axialGain", "lateralGain", "headingGain"};

    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive.Params params = MecanumDrive.PARAMS;
        if (params.kV == 0 || params.trackWidthTicks == 0) {
            throw new RuntimeException("Not tuned yet: do tuning steps 4 and 6 first "
                    + "(kV and trackWidthTicks in MecanumDrive are still 0).");
        }

        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        telemetry.addLine("Step 8: Feedback Tuner (axialGain, lateralGain, headingGain)");
        telemetry.addLine(String.format(Locale.US,
                "The robot drives forward and back %.0f in (up to %.0f in/s), over and over. Clear 6 ft in front.",
                DISTANCE, Math.min(MAX_SPEED, params.maxWheelVel)));
        telemetry.addLine("D-pad UP/DOWN = pick a gain, RIGHT/LEFT = change it.");
        telemetry.update();

        waitForStart();

        String lastTrip = "Last trip: (first trip running)";
        if (params.axialGain == 0 && params.lateralGain == 0 && params.headingGain == 0) {
            params.axialGain = STARTING_GAIN;
            params.lateralGain = STARTING_GAIN;
            params.headingGain = STARTING_GAIN;
            lastTrip = String.format(Locale.US, "Gains were 0, so they start at %.1f. (first trip running)", STARTING_GAIN);
        }
        int selected = 0;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;

        VelConstraint speedLimit = new TranslationalVelConstraint(Math.min(MAX_SPEED, params.maxWheelVel));
        AccelConstraint accelLimit = new ProfileAccelConstraint(
                Math.max(-MAX_ACCEL, params.minProfileAccel), Math.min(MAX_ACCEL, params.maxProfileAccel));

        while (opModeIsActive()) {
            Action trip = drive.actionBuilder(new Pose2d(0, 0, 0))
                    .lineToX(DISTANCE, speedLimit, accelLimit)
                    .lineToX(0, speedLimit, accelLimit)
                    .build();
            double maxSideways = 0, maxTurn = 0;
            boolean stopped = false;

            boolean running = true;
            while (opModeIsActive() && running) {
                running = trip.run(new TelemetryPacket());

                Pose2d pose = drive.localizer.getPose();
                boolean offLine = Math.abs(pose.position.y) > MAX_OFF_LINE
                        || Math.abs(Math.toDegrees(pose.heading.toDouble())) > MAX_TURN_DEG
                        || pose.position.x < -MAX_OFF_LINE || pose.position.x > DISTANCE + MAX_OFF_LINE;
                if (offLine) {
                    waitForRestart(drive);
                    lastTrip = "Last trip: STOPPED, the robot got too far off its line. "
                            + "If it shook, lower the gain you raised last.";
                    stopped = true;
                    running = false;
                    continue;
                }
                maxSideways = Math.max(maxSideways, Math.abs(pose.position.y));
                maxTurn = Math.max(maxTurn, Math.abs(Math.toDegrees(pose.heading.toDouble())));

                // Gamepad adjustments (once per press). The gains are used right away.
                if (gamepad1.dpad_up && !lastUp) selected = (selected + 2) % 3;
                if (gamepad1.dpad_down && !lastDown) selected = (selected + 1) % 3;
                if (gamepad1.dpad_right && !lastRight) changeGain(params, selected, GAIN_STEP);
                if (gamepad1.dpad_left && !lastLeft) changeGain(params, selected, -GAIN_STEP);
                lastUp = gamepad1.dpad_up;
                lastDown = gamepad1.dpad_down;
                lastRight = gamepad1.dpad_right;
                lastLeft = gamepad1.dpad_left;

                double[] gains = {params.axialGain, params.lateralGain, params.headingGain};
                for (int i = 0; i < 3; i++) {
                    telemetry.addLine(String.format(Locale.US, "%s %s = %.1f",
                            i == selected ? ">" : "  ", GAIN_NAMES[i], gains[i]));
                }
                telemetry.addLine(lastTrip);
                telemetry.addLine("Raise a gain until the robot corrects quickly. Lower it if the robot shakes.");
                telemetry.addLine("Push and twist the robot to test. Then write the gains in MecanumDrive.java.");
                telemetry.update();
            }

            if (!opModeIsActive() || stopped) {
                continue;
            }
            Pose2d end = drive.localizer.getPose();
            lastTrip = String.format(Locale.US,
                    "Last trip: ended %.1f in and %.1f deg off the start. Drifted up to %.1f in sideways, turned up to %.1f deg.",
                    Math.hypot(end.position.x, end.position.y), Math.abs(Math.toDegrees(end.heading.toDouble())),
                    maxSideways, maxTurn);
        }
    }

    /** Stops the robot and waits for B; then wherever the robot is becomes the start, facing forward. */
    private void waitForRestart(MecanumDrive drive) {
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        while (opModeIsActive() && !gamepad1.b) {
            telemetry.addLine("STOPPED: the robot got too far off its line.");
            telemetry.addLine("Put it back at the start (facing the same way) and press B.");
            telemetry.update();
            idle();
        }
        drive.localizer.setPose(new Pose2d(0, 0, 0));
    }

    private static void changeGain(MecanumDrive.Params params, int which, double change) {
        if (which == 0) params.axialGain = Math.max(0, params.axialGain + change);
        if (which == 1) params.lateralGain = Math.max(0, params.lateralGain + change);
        if (which == 2) params.headingGain = Math.max(0, params.headingGain + change);
    }
}
