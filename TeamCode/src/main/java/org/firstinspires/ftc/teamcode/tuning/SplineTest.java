package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Locale;

/**
 * Tuning step 9 (final check): drives a curve to (30, 30), then to (0, 60).
 * The robot should end 60" to the left of where it started, facing the opposite way.
 * The Driver Hub shows where it thinks it ended; check that with a tape measure.
 */
public final class SplineTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        if (MecanumDrive.PARAMS.kV == 0 || MecanumDrive.PARAMS.trackWidthTicks == 0) {
            throw new RuntimeException("Not tuned yet: do tuning steps 4 and 6 first "
                    + "(kV and trackWidthTicks in MecanumDrive are still 0).");
        }

        Pose2d beginPose = new Pose2d(0, 0, 0);
        MecanumDrive drive = new MecanumDrive(hardwareMap, beginPose);

        telemetry.addLine("Step 9: Spline Test. Needs 4 ft ahead and 6 ft to the left.");
        telemetry.update();

        waitForStart();

        Actions.runBlocking(
            drive.actionBuilder(beginPose)
                    .splineTo(new Vector2d(30, 30), Math.PI / 2)
                    .splineTo(new Vector2d(0, 60), Math.PI)
                    .build());

        Pose2d end = drive.localizer.getPose();
        telemetry.addLine("Should end at x 0, y 60, heading 180 (60 in to the left, facing back).");
        telemetry.addLine(String.format(Locale.US, "Ended at x %.1f, y %.1f, heading %.0f",
                end.position.x, end.position.y, Math.toDegrees(end.heading.toDouble())));
        telemetry.update();
        while (opModeIsActive()) {
            idle();
        }
    }
}
