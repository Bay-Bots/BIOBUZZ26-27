package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.ArrayList;
import java.util.List;

/**
 * redAllianceAndWeAreBetterTeamSoYeah: shoots, reads the AprilTags with the Limelight, and splines across
 * the field in field coordinates, going under the center structure.
 *
 * WHAT IT DOES
 *   1. At the start spot: shootAllBalls(). Afterwards the spin motor and the intake are off.
 *   2. getStartSide(): the Limelight looks for up to 2 seconds. Any tag 34-37 = UP, otherwise DOWN.
 *   3. If the start side is UP, the robot stays at the start spot and is done.
 *      If the start side is DOWN:
 *        a. It drives to the second spot (-53.7, -23), under the center structure.
 *        b. It runs the intake for 5 seconds.
 *        c. getSecondSide(): the Limelight looks for up to 2 seconds. Any tag 30-33 = UP, otherwise DOWN.
 *        d. If the second side is UP, it runs shootAllBalls().
 *        e. It drives to the third spot (-47.1, -57.6).
 *   The longest run (DOWN, then UP) takes about 27 seconds.
 *
 *   Start   (62.3, -11.6)   heading 0      front against the +x wall
 *   Via     (0, -43)        heading -90    under the center structure, without stopping
 *   Second  (-53.7, -23)    heading -180   facing the -x wall, and stops
 *   Third   (-47.1, -57.6)  heading -90    facing the -y wall
 *
 * It uses OB TeleOp Consolidated's parts, with the same names and settings: the drive and the Pinpoint
 * (Road Runner), the spin motor "spinMotor", the intake "intakeLeft" + "intakeRight" (SpinMotor and Intake
 * from RoadRunnerExampleAuto), the Limelight "limelight" and the turret servo "camServo". The turret doesn't
 * aim here: it stays at the TeleOp's Init position, so the camera only sees the tags in front of it. During
 * Init, the Driver Hub lists the tags the camera sees, so you can check before pressing START.
 *
 * Run it only AFTER Road Runner is tuned (see ROADRUNNER_GUIDE.md). It launches anything that is loaded.
 *
 * FIELD COORDINATES: inches from the center of the field, the same as the MeepMeep window: +x is to the
 * right, +y is up, heading 0 faces +x and positive angles turn counter-clockwise. The field runs from -72
 * to +72. MeepMeepTesting.java has the same two paths, so preview them there before running on the robot.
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
@Autonomous(name = "redAllianceAndWeAreBetterTeamSoYeah", group = "Road Runner")
public class redAllianceAndWeAreBetterTeamSoYeah extends LinearOpMode {

    // Where the robot starts, in field coordinates. Keep this the same as START_POSE in MeepMeepTesting
    // and coordinatePointsGet.
    public static final Pose2d START_POSE = new Pose2d(62.3, -11.6, Math.toRadians(0));

    // shootAllBalls(): runs the spin motor and the intake for this long, then turns both off.
    private static final double SHOOT_TIME_SEC = 5.0;
    // Spin motor speed for shootAllBalls(). 2500 RPM is the TeleOp's starting speed. For a real match,
    // use the RPM in the TeleOp's distance table for how far the robot is from the goal.
    private static final double SHOOT_RPM = 2500.0;
    // How long the intake runs at the second spot
    private static final double INTAKE_TIME_SEC = 5.0;

    // The longest getStartSide() and getSecondSide() look for tags. Each stops early once it sees a tag
    // from the row it's looking for, because the answer is UP then.
    private static final double LOOK_TIME_SEC = 2.0;

    // The tags that mean UP
    private static final int START_UP_FIRST_TAG = 34, START_UP_LAST_TAG = 37;   // getStartSide()
    private static final int SECOND_UP_FIRST_TAG = 30, SECOND_UP_LAST_TAG = 33; // getSecondSide()

    // Limelight settings, the same as OB TeleOp Consolidated
    private static final int PIPELINE_INDEX = 0;       // the Limelight pipeline set up for AprilTags
    private static final long MAX_RESULT_AGE_MS = 250; // an older result means the Limelight stopped sending
    // Where the turret servo stays: SERVO_START_POS in OB TeleOp Consolidated, where its Init puts it
    private static final double TURRET_POSITION = 0.32;

    public enum Side { UP, DOWN }

    private Side startSide = null;  // null = hasn't looked yet
    private Side secondSide = null;

    private MecanumDrive drive;
    private RoadRunnerExampleAuto.SpinMotor spin;
    private RoadRunnerExampleAuto.Intake intake;
    private Limelight3A limelight;

    @Override
    public void runOpMode() {
        drive = new MecanumDrive(hardwareMap, START_POSE);
        spin = new RoadRunnerExampleAuto.SpinMotor(hardwareMap);
        intake = new RoadRunnerExampleAuto.Intake(hardwareMap);
        Servo turret = hardwareMap.get(Servo.class, "camServo");
        turret.setPosition(TURRET_POSITION);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // Build the paths BEFORE start, so the robot moves the instant it's told to.
        // ============================== PATH START ==============================
        // Start -> second spot, under the center structure.
        Action toSecondSpot = drive.actionBuilder(START_POSE)
                // 1) Leave the wall moving down and to the left (-135): away from the wall the robot faces,
                //    and toward the gap under the center structure.
                .setTangent(Math.toRadians(-135))
                // 2) Go under the center structure, through (0, -43), moving toward -x (the last 180). The
                //    robot faces -90 there, so it turns clockwise (right) the whole way from 0 to -180; 90
                //    would turn it the other way. It keeps moving into the next spline. A higher y (like
                //    -40) passes closer to the center structure, a lower one (like -50) farther away.
                .splineToSplineHeading(new Pose2d(0, -43, Math.toRadians(-90)), Math.toRadians(180))
                // 3) Come up to the second spot (-53.7, -23), facing -180, arriving moving up and to the
                //    left (135). It stops there.
                .splineToSplineHeading(new Pose2d(-53.7, -23, Math.toRadians(-180)), Math.toRadians(135))
                .build();

        // Second spot -> third spot.
        Action toThirdSpot = drive.actionBuilder(new Pose2d(-53.7, -23, Math.toRadians(-180)))
                // 4) Leave moving down and to the right (-45), away from the wall element in front of the
                //    robot.
                .setTangent(Math.toRadians(-45))
                // 5) Spline to the third spot (-47.1, -57.6), turning counter-clockwise from -180 to -90 on
                //    the way. It gets there moving toward -y (the last -90), front first.
                .splineToLinearHeading(new Pose2d(-47.1, -57.6, Math.toRadians(-90)), Math.toRadians(-90))
                .build();
        // =============================== PATH END ===============================

        // The Limelight takes a while to boot, so keep asking until it switches pipelines.
        while (opModeInInit() && !limelight.pipelineSwitch(PIPELINE_INDEX)) {
            telemetry.addLine("Waiting for the Limelight to respond");
            telemetry.update();
            sleep(500);
        }
        // Without start(), getLatestResult() always returns null.
        limelight.start();

        // Until START: show what the camera sees, so you can check it's pointed at the tags.
        while (opModeInInit()) {
            telemetry.addLine("redAllianceAndWeAreBetterTeamSoYeah. Is the robot at (62.3, -11.6), facing +x,");
            telemetry.addLine("with its front (motorFront end) against the +x wall? Press START.");
            telemetry.addData("Limelight sees tags", tagsText(tagsInView()));
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        // 1) Shoot from the start spot. shootAllBalls() turns the motors off when it's done.
        shootAllBalls();

        // 2) Which side is it?
        getStartSide();

        if (startSide == Side.DOWN) {
            // 3a) Drive to the second spot.
            driveAlong(toSecondSpot);
            // 3b) Run the intake for 5 seconds.
            runIntake(INTAKE_TIME_SEC);
            // 3c) Which side is it now?
            getSecondSide();
            // 3d) If UP, shoot first.
            if (secondSide == Side.UP) {
                shootAllBalls();
            }
            // 3e) Drive to the third spot.
            driveAlong(toThirdSpot);
        }
        // If the start side is UP, the robot stays at the start spot.

        limelight.stop();

        // Where Road Runner thinks the robot ended up: compare with the path, and check with a tape measure.
        Pose2d end = drive.localizer.getPose();
        while (opModeIsActive()) {
            telemetry.addData("Start side", startSide);
            telemetry.addData("Second side", secondSide == null ? "didn't look (start side UP)" : secondSide);
            telemetry.addData("Ended at x (in)", "%.1f", end.position.x);
            telemetry.addData("Ended at y (in)", "%.1f", end.position.y);
            telemetry.addData("Ended at heading (deg)", "%.1f", Math.toDegrees(end.heading.toDouble()));
            telemetry.update();
            sleep(100);
        }
    }

    /**
     * Shoots everything that's loaded: runs the spin motor and the intake for SHOOT_TIME_SEC (5 s), then
     * turns both off. The intake waits for the spin motor to get up to speed first (2 s at most), like
     * pressing LT and then holding RT in the TeleOp, so the first ball isn't launched too slowly.
     */
    private void shootAllBalls() {
        if (!opModeIsActive()) return;
        telemetry.addLine("shootAllBalls()");
        telemetry.update();
        Actions.runBlocking(new SequentialAction(
                spin.start(SHOOT_RPM),
                new ParallelAction(
                        new SleepAction(SHOOT_TIME_SEC),
                        new SequentialAction(spin.waitUntilAtSpeed(), intake.on())),
                intake.off(),
                spin.stop()));
    }

    /** Runs the intake (like holding RT) for this many seconds, then stops it. */
    private void runIntake(double seconds) {
        if (!opModeIsActive()) return;
        telemetry.addLine("Running the intake");
        telemetry.update();
        Actions.runBlocking(new SequentialAction(intake.on(), new SleepAction(seconds), intake.off()));
    }

    /** Follows a path built with drive.actionBuilder. */
    private void driveAlong(Action path) {
        if (!opModeIsActive()) return;
        Actions.runBlocking(path);
    }

    /**
     * Looks with the Limelight for up to LOOK_TIME_SEC (2 s). If it sees any tag from 34 to 37,
     * startSide = UP. Otherwise, startSide = DOWN.
     */
    private Side getStartSide() {
        startSide = seesTag("getStartSide()", START_UP_FIRST_TAG, START_UP_LAST_TAG) ? Side.UP : Side.DOWN;
        return startSide;
    }

    /**
     * Looks with the Limelight for up to LOOK_TIME_SEC (2 s). If it sees any tag from 30 to 33,
     * secondSide = UP. Otherwise, secondSide = DOWN.
     */
    private Side getSecondSide() {
        secondSide = seesTag("getSecondSide()", SECOND_UP_FIRST_TAG, SECOND_UP_LAST_TAG) ? Side.UP : Side.DOWN;
        return secondSide;
    }

    /**
     * Watches the Limelight for up to LOOK_TIME_SEC. Returns true as soon as it sees a tag with an id from
     * firstTag to lastTag, or false if it doesn't see one in time.
     */
    private boolean seesTag(String name, int firstTag, int lastTag) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < LOOK_TIME_SEC) {
            List<Integer> tags = tagsInView();
            for (int id : tags) {
                if (id >= firstTag && id <= lastTag) return true;
            }
            telemetry.addLine(name + ": looking for tags " + firstTag + "-" + lastTag);
            telemetry.addData("Limelight sees tags", tagsText(tags));
            telemetry.update();
            sleep(10);
        }
        return false;
    }

    /** The ids of the AprilTags the Limelight sees right now (empty if none, or if it isn't sending data). */
    private List<Integer> tagsInView() {
        List<Integer> ids = new ArrayList<>();
        LLResult result = limelight.getLatestResult();
        if (result == null || result.getStaleness() > MAX_RESULT_AGE_MS) return ids;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) return ids;
        for (LLResultTypes.FiducialResult tag : tags) {
            ids.add(tag.getFiducialId());
        }
        return ids;
    }

    private static String tagsText(List<Integer> tags) {
        return tags.isEmpty() ? "none" : tags.toString();
    }
}
