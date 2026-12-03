package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

/**
 * Tuning step 9 (final check): drives a curve to (30, 30), then to (0, 60).
 * The robot should end 60" to the left of where it started, facing the opposite way.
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

        waitForStart();

        Actions.runBlocking(
            drive.actionBuilder(beginPose)
                    .splineTo(new Vector2d(30, 30), Math.PI / 2)
                    .splineTo(new Vector2d(0, 60), Math.PI)
                    .build());
    }
}
