package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

/**
 * Tuning step 8: drives forward and back DISTANCE inches over and over, correcting itself as it goes.
 * Tune axialGain, lateralGain and headingGain in FTC Dashboard while it runs (see ROADRUNNER_GUIDE.md).
 */
public final class ManualFeedbackTuner extends LinearOpMode {
    public static double DISTANCE = 64;

    @Override
    public void runOpMode() throws InterruptedException {
        if (MecanumDrive.PARAMS.kV == 0 || MecanumDrive.PARAMS.trackWidthTicks == 0) {
            throw new RuntimeException("Not tuned yet: do tuning steps 4 and 6 first "
                    + "(kV and trackWidthTicks in MecanumDrive are still 0).");
        }

        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        waitForStart();

        while (opModeIsActive()) {
            Actions.runBlocking(
                drive.actionBuilder(new Pose2d(0, 0, 0))
                        .lineToX(DISTANCE)
                        .lineToX(0)
                        .build());
        }
    }
}
