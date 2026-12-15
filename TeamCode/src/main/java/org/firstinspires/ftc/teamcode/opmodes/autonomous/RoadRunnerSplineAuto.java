package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

/**
 * RR Spline Auto: splines across the field, in field coordinates, going under the center structure.
 * Driving only: it doesn't use the spin motor, intake or turret.
 *
 *   Start   (62.3, -11.6)   heading 0      front against the +x wall
 *   Via     (0, -50)        heading -90    under the center structure, without stopping
 *   Then    (-53.7, -23)    heading -180   facing the -x wall, and stops
 *   End     (-47.1, -57.6)  heading -90    facing the -y wall
 *
 * Run it only AFTER Road Runner is tuned (see ROADRUNNER_GUIDE.md).
 *
 * FIELD COORDINATES: inches from the center of the field, the same as the MeepMeep window: +x is to the
 * right, +y is up, heading 0 faces +x and positive angles turn counter-clockwise. The field runs from -72
 * to +72. MeepMeepTesting.java runs this same path, so preview it there before running it on the robot.
 *
 * PLACING THE ROBOT: its center goes at (62.3, -11.6), facing +x: 9.7" from the +x wall, so an 18" robot
 * has its front (the motorFront end) right against that wall, and 11.6" toward -y from the middle of the
 * field. Keep the robot still when you press INIT.
 *
 * WHY NOT splineTo: splineTo makes the robot face the way it drives. This robot starts facing the wall,
 * so splineTo would drive it forward, into the wall, before curving around. Instead:
 *   - setTangent(angle) picks the direction the robot starts MOVING, whichever way it faces.
 *   - splineToLinearHeading(pose, angle) drives a curve to pose's x and y, turning steadily to face
 *     pose's heading on the way (mecanum can drive one way while facing another). The last angle is the
 *     direction it's moving when it gets there.
 *   - splineToSplineHeading(pose, angle) is the same, but it starts and stops turning smoothly, so the
 *     robot can drive from one spline straight into the next. Between two splineToLinearHeading moves
 *     that turn at different rates, Road Runner stops the robot.
 */
@Autonomous(name = "RR Spline Auto", group = "Road Runner")
public class RoadRunnerSplineAuto extends LinearOpMode {

    // Where the robot starts, in field coordinates. Keep this the same as START_POSE in MeepMeepTesting
    // and coordinatePointsGet.
    public static final Pose2d START_POSE = new Pose2d(62.3, -11.6, Math.toRadians(0));

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap, START_POSE);

        // Build the path BEFORE start, so the robot moves the instant START is pressed.
        // ============================== PATH START ==============================
        Action path = drive.actionBuilder(START_POSE)
                // 1) Leave the wall moving down and to the left (-120): away from the wall the robot faces,
                //    and toward the gap under the center structure.
                .setTangent(Math.toRadians(-120))
                // 2) Go under the center structure, through (0, -50), moving toward -x (the last 180). The
                //    robot faces -90 there, so it turns clockwise (right) the whole way from 0 to -180; 90
                //    would turn it the other way. It keeps moving into the next spline.
                .splineToSplineHeading(new Pose2d(0, -50, Math.toRadians(-90)), Math.toRadians(180))
                // 3) Come up to (-53.7, -23), facing -180, arriving moving up and to the left (120). It stops
                //    there.
                .splineToSplineHeading(new Pose2d(-53.7, -23, Math.toRadians(-180)), Math.toRadians(120))
                // 4) Start the next spline moving down and to the right (-45). Without this line, the robot
                //    wouldn't stop at (-53.7, -23): it would keep going up and to the left, almost into the
                //    wall element there.
                .setTangent(Math.toRadians(-45))
                // 5) Spline to (-47.1, -57.6), turning counter-clockwise from -180 to -90 on the way. It gets
                //    there moving toward -y (the last -90), front first.
                .splineToLinearHeading(new Pose2d(-47.1, -57.6, Math.toRadians(-90)), Math.toRadians(-90))
                .build();
        // =============================== PATH END ===============================

        telemetry.addLine("RR Spline Auto. Is the robot at (62.3, -11.6), facing +x, with its front");
        telemetry.addLine("(motorFront end) against the +x wall? Press START.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // Runs the whole path.
        Actions.runBlocking(path);

        // Where Road Runner thinks the robot ended up: compare with the last point in the path, and check
        // with a tape measure.
        Pose2d end = drive.localizer.getPose();
        telemetry.addData("Ended at x (in)", "%.1f", end.position.x);
        telemetry.addData("Ended at y (in)", "%.1f", end.position.y);
        telemetry.addData("Ended at heading (deg)", "%.1f", Math.toDegrees(end.heading.toDouble()));
        telemetry.update();
        while (opModeIsActive()) {
            idle();
        }
    }
}
