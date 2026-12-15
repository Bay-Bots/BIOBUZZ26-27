package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * coordinatePointsGet: move the robot anywhere on the field, and the Driver Hub shows where it is in
 * MeepMeep coordinates, measured by the Pinpoint odometry. Use it to find the points for a path: put
 * the robot where it should go, read the numbers, and type them into MeepMeepTesting.java.
 *
 * HOW TO USE IT (Driver Station: TeleOp list, group "Road Runner")
 *   1. Put the robot on its start spot, facing the way it starts in MeepMeep.
 *   2. Keep it still and press INIT (the Pinpoint resets its gyro then). Press START.
 *   3. Move the robot to a spot you want, either way:
 *        - Push it by hand. The wheels roll freely. Don't lift it: the odometry pods only count while
 *          they touch the floor.
 *        - Or drive with gamepad 1, at half speed: left stick drives, right stick turns. Stick forward
 *          drives toward the motorFront end (Road Runner's front), the opposite of our TeleOp.
 *   4. The screen shows x, y and heading, and the same spot as Road Runner code
 *      (new Vector2d(...) and new Pose2d(...)), ready to type into a path.
 *      A saves the spot to a numbered list on the screen; B deletes the last saved one.
 *   5. Lifted the robot, or it got knocked around? Put it back on the start spot and run this again.
 *
 * COORDINATES: the same as MeepMeep and Road Runner. Inches, and heading in degrees (in code, write
 * Math.toRadians(heading)); turning left (counter-clockwise) makes heading go up. They count from
 * START_POSE below: with (0, 0, 0), +x is the way the robot faced at the start and +y is its left.
 * START_POSE must be the same here as in MeepMeepTesting.java and your auto, or the points end up in
 * the wrong place.
 */
@TeleOp(name = "coordinatePointsGet", group = "Road Runner")
public class coordinatePointsGet extends LinearOpMode {

    // Where the robot is when you press INIT. Keep this the same as START_POSE in MeepMeepTesting.java
    // (and your auto). This is redAllianceAndWeAreBetterTeamSoYeah's start spot in field coordinates:
    // start the robot there, facing +x, and the screen shows field coordinates (see ROADRUNNER_GUIDE.md).
    // (0, 0, 0) would mean "wherever the robot starts, facing forward", like RoadRunnerExampleAuto.
    public static final Pose2d START_POSE = new Pose2d(62.3, -11.6, Math.toRadians(0));

    // Top power when driving with the sticks (0 to 1). Low so it's easy to stop on a spot.
    public static final double DRIVE_POWER = 0.5;

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap, START_POSE);
        GoBildaPinpointDriver pinpoint = ((PinpointLocalizer) drive.localizer).driver;

        // Let the wheels roll freely so the robot is easy to push (MecanumDrive sets them to BRAKE).
        // The motors only get power from the gamepad sticks.
        for (DcMotorEx motor : new DcMotorEx[] {drive.leftFront, drive.leftBack, drive.rightBack, drive.rightFront}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        telemetry.addLine("coordinatePointsGet: the robot's MeepMeep coordinates, from the Pinpoint.");
        telemetry.addLine("Where the robot was at INIT counts as START_POSE: " + poseCode(START_POSE));
        telemetry.addLine("Not on the start spot? Put it there and press INIT again.");
        telemetry.addLine();
        telemetry.addLine("Press START. Then push the robot by hand, or drive with gamepad 1:");
        telemetry.addLine("left stick drives (forward = toward the motorFront end), right stick turns.");
        telemetry.addLine("A = save a spot, B = delete the last saved spot.");
        telemetry.update();

        waitForStart();

        List<String> savedPoints = new ArrayList<>();
        boolean lastA = false, lastB = false;

        while (opModeIsActive()) {
            // Sticks drive like tuning step 2b, slower. Centered sticks = no power, so it can be pushed.
            drive.setDrivePowers(new PoseVelocity2d(
                    new Vector2d(
                            -gamepad1.left_stick_y * DRIVE_POWER,
                            -gamepad1.left_stick_x * DRIVE_POWER
                    ),
                    -gamepad1.right_stick_x * DRIVE_POWER
            ));

            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();

            // A saves this spot, B deletes the last saved one (once per press).
            if (gamepad1.a && !lastA) {
                savedPoints.add(poseCode(pose));
            }
            if (gamepad1.b && !lastB && !savedPoints.isEmpty()) {
                savedPoints.remove(savedPoints.size() - 1);
            }
            lastA = gamepad1.a;
            lastB = gamepad1.b;

            // The localizer only moves the pose while the Pinpoint says READY.
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
                telemetry.addLine("Pinpoint: " + status + " (not READY), so these numbers aren't updating.");
                telemetry.addLine("Check the pod cables (X and Y ports). Keep the robot still at INIT.");
            }
            telemetry.addLine("Push the robot by hand, or drive with gamepad 1.");
            telemetry.addLine(String.format(Locale.US, "x %.1f   y %.1f   heading %.1f   (inches, degrees)",
                    round1(pose.position.x), round1(pose.position.y), round1(headingDegrees(pose))));
            telemetry.addLine(vectorCode(pose));
            telemetry.addLine(poseCode(pose));
            telemetry.addLine();
            telemetry.addLine("A = save this spot, B = delete the last saved one");
            for (int i = 0; i < savedPoints.size(); i++) {
                telemetry.addLine((i + 1) + ") " + savedPoints.get(i));
            }
            telemetry.update();
        }
    }

    /** The spot as Road Runner code, to 0.1: new Pose2d(24.3, -12.5, Math.toRadians(90.0)) */
    private static String poseCode(Pose2d pose) {
        return String.format(Locale.US, "new Pose2d(%.1f, %.1f, Math.toRadians(%.1f))",
                round1(pose.position.x), round1(pose.position.y), round1(headingDegrees(pose)));
    }

    /** Just the position as Road Runner code, to 0.1: new Vector2d(24.3, -12.5) */
    private static String vectorCode(Pose2d pose) {
        return String.format(Locale.US, "new Vector2d(%.1f, %.1f)",
                round1(pose.position.x), round1(pose.position.y));
    }

    /** Heading in degrees, from -180 to 180. Counter-clockwise (turning left) is positive. */
    private static double headingDegrees(Pose2d pose) {
        return Math.toDegrees(pose.heading.toDouble());
    }

    /** Rounds to 0.1, and shows a tiny negative number like -0.04 as 0.0 instead of -0.0. */
    private static double round1(double value) {
        return Math.round(value * 10) / 10.0;
    }
}
