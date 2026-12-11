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
 * from the first trip. If the robot gets too far off, it stops, shows why, and waits for B; then
 * it drives itself back to the start and keeps going.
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
    /** A trip stops if the robot gets this far off its line or past either end (in), or turns this much (degrees). */
    public static double MAX_OFF_LINE = 8;
    public static double MAX_TURN_DEG = 20;

    private static final String[] GAIN_NAMES = {"axialGain", "lateralGain", "headingGain"};

    private int selected = 0;
    private boolean lastUp, lastDown, lastLeft, lastRight;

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

        VelConstraint speedLimit = new TranslationalVelConstraint(Math.min(MAX_SPEED, params.maxWheelVel));
        AccelConstraint accelLimit = new ProfileAccelConstraint(
                Math.max(-MAX_ACCEL, params.minProfileAccel), Math.min(MAX_ACCEL, params.maxProfileAccel));

        while (opModeIsActive()) {
            Action trip = drive.actionBuilder(new Pose2d(0, 0, 0))
                    .lineToX(DISTANCE, speedLimit, accelLimit)
                    .lineToX(0, speedLimit, accelLimit)
                    .build();
            double maxSideways = 0, maxTurn = 0;
            String stopReason = null;

            boolean running = true;
            while (opModeIsActive() && running) {
                running = trip.run(new TelemetryPacket());

                Pose2d pose = drive.localizer.getPose();
                stopReason = offLineReason(pose);
                if (stopReason != null) {
                    break;
                }
                maxSideways = Math.max(maxSideways, Math.abs(pose.position.y));
                maxTurn = Math.max(maxTurn, Math.abs(Math.toDegrees(pose.heading.toDouble())));

                handleGainButtons(params);
                showGains(params);
                telemetry.addLine(lastTrip);
                telemetry.addLine("Raise a gain until the robot corrects quickly. Lower it if the robot shakes.");
                telemetry.addLine("Push and twist the robot to test. Then write the gains in MecanumDrive.java.");
                telemetry.update();
            }
            if (!opModeIsActive()) {
                break;
            }

            if (stopReason != null) {
                lastTrip = "Last trip: STOPPED, the robot " + stopReason + ".";
                waitForB(drive, params, stopReason);
                driveBackToStart(drive, speedLimit, accelLimit);
                continue;
            }

            Pose2d end = drive.localizer.getPose();
            lastTrip = String.format(Locale.US,
                    "Last trip: ended %.1f in and %.1f deg off the start. Drifted up to %.1f in sideways, turned up to %.1f deg.",
                    Math.hypot(end.position.x, end.position.y), Math.abs(Math.toDegrees(end.heading.toDouble())),
                    maxSideways, maxTurn);
        }
    }

    /** Why the robot is too far off to keep going, or null if it's fine. */
    private static String offLineReason(Pose2d pose) {
        double x = pose.position.x, y = pose.position.y;
        double turn = Math.abs(Math.toDegrees(pose.heading.toDouble()));
        if (Math.abs(y) > MAX_OFF_LINE) {
            return String.format(Locale.US, "drifted %.1f in sideways (limit %.0f)", Math.abs(y), MAX_OFF_LINE);
        }
        if (turn > MAX_TURN_DEG) {
            return String.format(Locale.US, "turned %.0f deg (limit %.0f)", turn, MAX_TURN_DEG);
        }
        if (x > DISTANCE + MAX_OFF_LINE) {
            return String.format(Locale.US, "rolled %.1f in past the far end (limit %.0f)", x - DISTANCE, MAX_OFF_LINE);
        }
        if (x < -MAX_OFF_LINE) {
            return String.format(Locale.US, "rolled %.1f in past the start (limit %.0f)", -x, MAX_OFF_LINE);
        }
        return null;
    }

    /** Stops the robot and waits for B. The gains can still be changed while it waits. */
    private void waitForB(MecanumDrive drive, MecanumDrive.Params params, String stopReason) {
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        while (opModeIsActive() && !gamepad1.b) {
            handleGainButtons(params);
            telemetry.addLine("STOPPED: the robot " + stopReason + ".");
            telemetry.addLine("If it was shaking, lower the gain you raised last.");
            telemetry.addLine("Press B: it drives itself back to the start and keeps going.");
            showGains(params);
            telemetry.update();
            idle();
        }
    }

    /** Drives back to the start point (0, 0), facing forward, using the current gains. */
    private void driveBackToStart(MecanumDrive drive, VelConstraint speedLimit, AccelConstraint accelLimit) {
        Pose2d here = drive.localizer.getPose();
        boolean atStart = Math.hypot(here.position.x, here.position.y) < 1;
        boolean facingForward = Math.abs(Math.toDegrees(here.heading.toDouble())) < 2;
        if (atStart && facingForward) {
            return;
        }
        Action back = atStart
                ? drive.actionBuilder(here).turnTo(0).build()
                : drive.actionBuilder(here)
                        .strafeToLinearHeading(new Vector2d(0, 0), 0, speedLimit, accelLimit)
                        .build();
        while (opModeIsActive() && back.run(new TelemetryPacket())) {
            telemetry.addLine("Driving back to the start...");
            telemetry.update();
        }
    }

    /** D-pad UP/DOWN picks a gain, RIGHT/LEFT changes it (once per press). Used right away. */
    private void handleGainButtons(MecanumDrive.Params params) {
        if (gamepad1.dpad_up && !lastUp) selected = (selected + 2) % 3;
        if (gamepad1.dpad_down && !lastDown) selected = (selected + 1) % 3;
        if (gamepad1.dpad_right && !lastRight) changeGain(params, selected, GAIN_STEP);
        if (gamepad1.dpad_left && !lastLeft) changeGain(params, selected, -GAIN_STEP);
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;
    }

    private void showGains(MecanumDrive.Params params) {
        double[] gains = {params.axialGain, params.lateralGain, params.headingGain};
        for (int i = 0; i < 3; i++) {
            telemetry.addLine(String.format(Locale.US, "%s %s = %.1f",
                    i == selected ? ">" : "  ", GAIN_NAMES[i], gains[i]));
        }
    }

    private static void changeGain(MecanumDrive.Params params, int which, double change) {
        if (which == 0) params.axialGain = Math.max(0, params.axialGain + change);
        if (which == 1) params.lateralGain = Math.max(0, params.lateralGain + change);
        if (which == 2) params.headingGain = Math.max(0, params.headingGain + change);
    }
}
