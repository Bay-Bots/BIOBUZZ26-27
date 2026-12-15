package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.opmodes.TagLockAndAutoRpm;

import java.util.List;

/**
 * redAllianceAndWeAreBetterTeamSoYeah: shoots, reads the AprilTags with the Limelight, and splines across
 * the field in field coordinates, going under the center structure.
 *
 * WHAT IT DOES
 *   From START to the very end, the turret runs the TeleOp's whole aiming program: TagLockAndAutoRpm, the
 *   same code OB TeleOp Consolidated runs (search back and forth, align, lock on, follow), plus turning the
 *   turret back when the robot turns. Nothing in the auto overrides it. The spin motor picks its speed from
 *   the tag distance, like in the TeleOp.
 *   1. At the start spot: shootAllBalls().
 *   2. getStartSide(): watches the Limelight for 2 s at most. Any tag 34-37 = UP, otherwise DOWN. It's only
 *      shown on the Driver Hub: the auto goes on either way.
 *   3. It drives to the second spot (-53.7, -23), under the center structure.
 *   4. It runs the intake for 5 seconds.
 *   5. If the Limelight has seen AprilTags (30-37) in the last 2 s: shootAllBalls() again.
 *   6. getSecondSide(): watches for 2 s at most. Any tag 30-33 = UP, otherwise DOWN. Only shown, like step 2.
 *   7. It drives to the third spot (-47.1, -57.6), and keeps aiming until the auto ends.
 *   A normal run takes about 25 s. Even if both shootAllBalls() run to their time limit, it finishes
 *   within the 30 s.
 *
 * shootAllBalls() FEEDS ONLY WHEN IT CAN HIT: the intake pushes balls into the spin motor only while the
 *   turret is LOCKED ON (green light) AND the spin motor is UP TO SPEED (aim.readyToShoot()). If either is
 *   lost, the intake stops and waits until both are back. It stops once it has fed for FEED_TIME_SEC. If it
 *   can't start feeding within SHOOT_START_TIMEOUT_SEC (no tags in view, for example), it doesn't shoot at
 *   all and moves on; it never shoots without the lock.
 *
 *   Start   (62.3, -11.6)   heading 0      front against the +x wall
 *   Via     (0, -39)        heading -90    under the center structure, without stopping
 *   Second  (-53.7, -23)    heading -180   facing the -x wall, and stops
 *   Third   (-47.1, -57.6)  heading -90    facing the -y wall
 *
 * It uses OB TeleOp Consolidated's parts, with the same names and settings: the drive and the Pinpoint
 * (Road Runner), the intake "intakeLeft" + "intakeRight", and, through TagLockAndAutoRpm, the Limelight
 * "limelight", the turret servo "camServo", the spin motor "spinMotor" and the RGB light "rgbLight".
 * During Init, the Driver Hub says whether the Limelight is sending data and lists the tags it sees.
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

    // shootAllBalls(): how long the intake feeds in all (only counting while the turret is locked on and
    // the spin motor is up to speed). Time it in the TeleOp: how long RT has to be held until the last
    // ball is launched.
    private static final double FEED_TIME_SEC = 3.0;
    // shootAllBalls() gives up, without shooting, if it can't start feeding within this long
    private static final double SHOOT_START_TIMEOUT_SEC = 4.0;
    // shootAllBalls() never takes longer than this in all, even if the feeding keeps stopping
    private static final double SHOOT_MAX_SEC = 7.0;

    // How long the intake runs at the second spot
    private static final double INTAKE_TIME_SEC = 5.0;

    // At the second spot, shootAllBalls() runs if the Limelight saw any tag 30-37 within this long
    private static final double TAGS_SEEN_RECENTLY_SEC = 2.0;

    // The longest getStartSide() and getSecondSide() watch for tags. Each stops early once it sees a tag
    // from the row it's looking for, because the answer is UP then.
    private static final double LOOK_TIME_SEC = 2.0;

    // The tags that mean UP
    private static final int START_UP_FIRST_TAG = 34, START_UP_LAST_TAG = 37;   // getStartSide()
    private static final int SECOND_UP_FIRST_TAG = 30, SECOND_UP_LAST_TAG = 33; // getSecondSide()

    // The intake, the same as OB TeleOp Consolidated: power for RT, and which way each motor turns
    // (INTAKE_POWER, INTAKE_LEFT_DIRECTION and INTAKE_RIGHT_DIRECTION there). If you flip one there,
    // flip it here too.
    private static final double INTAKE_POWER = 1.0;
    private static final DcMotorSimple.Direction INTAKE_LEFT_DIRECTION  = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction INTAKE_RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;

    public enum Side { UP, DOWN }

    private Side startSide = null;  // null = hasn't looked yet
    private Side secondSide = null;

    private MecanumDrive drive;
    private TagLockAndAutoRpm aim;  // the turret tag lock and the spin motor: the TeleOp's code
    private DcMotorEx intakeLeft, intakeRight;
    private String step = "";       // what the auto is doing, for the Driver Hub
    private String startShot = "not yet", secondShot = "not yet";   // how each shootAllBalls() went

    @Override
    public void runOpMode() {
        drive = new MecanumDrive(hardwareMap, START_POSE);
        // The turret goes to its start position here (180 degrees of turret from servo 0), like the
        // TeleOp's Init, and the Limelight starts
        aim = new TagLockAndAutoRpm(hardwareMap);

        // BRAKE so the rollers stop right away
        intakeLeft = hardwareMap.get(DcMotorEx.class, "intakeLeft");
        intakeRight = hardwareMap.get(DcMotorEx.class, "intakeRight");
        intakeLeft.setDirection(INTAKE_LEFT_DIRECTION);
        intakeRight.setDirection(INTAKE_RIGHT_DIRECTION);
        intakeLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setIntakePower(0.0);

        // Build the paths BEFORE start, so the robot moves the instant it's told to.
        // ============================== PATH START ==============================
        // Start -> second spot, under the center structure.
        Action toSecondSpot = drive.actionBuilder(START_POSE)
                // 1) Leave the wall moving down and to the left (-135): away from the wall the robot faces,
                //    and toward the gap under the center structure.
                .setTangent(Math.toRadians(-135))
                // 2) Go under the center structure, through (0, -39), moving toward -x (the last 180). The
                //    robot faces -90 there, so it turns clockwise (right) the whole way from 0 to -180; 90
                //    would turn it the other way. It keeps moving into the next spline. A higher y (like
                //    -38) passes closer to the center structure, a lower one (like -43) farther away. -39 leaves
                //    about 1" between an 18" robot and the structure's bottom-right corner; -37 or higher hits it.
                .splineToSplineHeading(new Pose2d(0, -39, Math.toRadians(-90)), Math.toRadians(180))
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

        // Until START: show what the camera sees. Nothing moves until START, and nothing waits for the
        // Limelight: if it's still booting, START works anyway and the turret starts once the data comes.
        while (opModeInInit()) {
            aim.readCameraOnly();
            telemetry.addLine("redAllianceAndWeAreBetterTeamSoYeah. Is the robot at (62.3, -11.6), facing +x,");
            telemetry.addLine("with its front (motorFront end) against the +x wall? Press START.");
            telemetry.addData("Limelight", aim.limelightStatus());
            telemetry.addData("Limelight sees tags", tagsText(aim.tagIdsInView()));
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) {
            aim.stop();
            return;
        }

        // 1) Shoot from the start spot. shootAllBalls() turns the motors off when it's done.
        startShot = shootAllBalls("at the start");

        // 2) Which side is it? Only shown on the Driver Hub: the auto goes on either way.
        getStartSide();

        // 3) Drive to the second spot.
        driveAlong("Driving to the second spot", toSecondSpot);

        // 4) Run the intake for 5 seconds.
        runIntake(INTAKE_TIME_SEC);

        // 5) Shoot again if the Limelight sees the AprilTags.
        if (aim.secondsSinceTargetSeen() <= TAGS_SEEN_RECENTLY_SEC) {
            secondShot = shootAllBalls("at the second spot");
        } else {
            secondShot = "skipped: no AprilTags seen";
        }

        // 6) Which side is it now? Only shown, like step 2.
        getSecondSide();

        // 7) Drive to the third spot.
        driveAlong("Driving to the third spot", toThirdSpot);

        // Done. The turret keeps aiming until the end of the auto, like in the TeleOp.
        step = "Done";
        while (opModeIsActive()) {
            aimUpdate();
            showStatus();
        }
        setIntakePower(0.0);
        aim.stop();
    }

    /**
     * Shoots everything that's loaded. Starts the spin motor (like LT; its speed comes from the tag
     * distance), then runs the intake (like holding RT) ONLY while the turret is locked on and the spin
     * motor is up to speed: if either is lost, the intake stops until both are back. Done once it has fed
     * for FEED_TIME_SEC. Gives up without shooting if it can't start within SHOOT_START_TIMEOUT_SEC, and
     * never takes longer than SHOOT_MAX_SEC. Afterwards the spin motor and the intake are off.
     *
     * @return how it went, for the Driver Hub
     */
    private String shootAllBalls(String where) {
        String name = "shootAllBalls() " + where;
        ElapsedTime total = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();
        double fedSec = 0;
        boolean feeding = false;
        String result;
        aim.spinOn();
        while (true) {
            double dt = loopTimer.seconds();
            loopTimer.reset();
            if (feeding) fedSec += dt;   // the intake ran since the last loop

            if (!opModeIsActive()) {
                result = "stopped";
                break;
            }
            if (fedSec >= FEED_TIME_SEC) {
                result = String.format("shot (fed %.1f s in %.1f s)", fedSec, total.seconds());
                break;
            }
            if (fedSec == 0 && total.seconds() >= SHOOT_START_TIMEOUT_SEC) {
                result = "DIDN'T SHOOT: never locked on with the motor up to speed";
                break;
            }
            if (total.seconds() >= SHOOT_MAX_SEC) {
                result = String.format("ran out of time (fed %.1f s)", fedSec);
                break;
            }

            aimUpdate();
            boolean ready = aim.readyToShoot();
            if (ready != feeding) {
                feeding = ready;
                setIntakePower(feeding ? INTAKE_POWER : 0.0);
            }
            step = name + (feeding ? String.format(": FEEDING (%.1f of %.1f s)", fedSec, FEED_TIME_SEC)
                    : !aim.isLocked() ? ": waiting for the turret to lock on"
                    : ": waiting for the spin motor to get up to speed");
            showStatus();
        }
        setIntakePower(0.0);
        aim.spinOff();
        return result;
    }

    /** Runs the intake (like holding RT) for this many seconds, then stops it. The turret keeps aiming. */
    private void runIntake(double seconds) {
        step = "Running the intake";
        ElapsedTime timer = new ElapsedTime();
        setIntakePower(INTAKE_POWER);
        while (opModeIsActive() && timer.seconds() < seconds) {
            aimUpdate();
            showStatus();
        }
        setIntakePower(0.0);
    }

    /** Follows a path built with drive.actionBuilder, with the turret aiming the whole way. */
    private void driveAlong(String what, Action path) {
        if (!opModeIsActive()) return;
        step = what;
        Actions.runBlocking(new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                aimUpdate();
                showStatus();
                return path.run(packet);
            }

            @Override
            public void preview(@NonNull Canvas fieldOverlay) {
                path.preview(fieldOverlay);
            }
        });
    }

    /**
     * Watches the Limelight for up to LOOK_TIME_SEC (2 s). If it sees any tag from 34 to 37,
     * startSide = UP. Otherwise, startSide = DOWN. Only shown on the Driver Hub.
     */
    private Side getStartSide() {
        startSide = seesTag("getStartSide()", START_UP_FIRST_TAG, START_UP_LAST_TAG) ? Side.UP : Side.DOWN;
        return startSide;
    }

    /**
     * Watches the Limelight for up to LOOK_TIME_SEC (2 s). If it sees any tag from 30 to 33,
     * secondSide = UP. Otherwise, secondSide = DOWN. Only shown on the Driver Hub.
     */
    private Side getSecondSide() {
        secondSide = seesTag("getSecondSide()", SECOND_UP_FIRST_TAG, SECOND_UP_LAST_TAG) ? Side.UP : Side.DOWN;
        return secondSide;
    }

    /**
     * Watches the Limelight for up to LOOK_TIME_SEC. Returns true as soon as the camera sees a tag with an
     * id from firstTag to lastTag (any tag in view, not only the ones the turret aims at), or false if it
     * doesn't see one in time. It only watches: the turret keeps running the TeleOp's aiming meanwhile.
     */
    private boolean seesTag(String name, int firstTag, int lastTag) {
        step = name + ": looking for tags " + firstTag + "-" + lastTag;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < LOOK_TIME_SEC) {
            aimUpdate();
            for (int id : aim.tagIdsInView()) {
                if (id >= firstTag && id <= lastTag) return true;
            }
            showStatus();
        }
        return false;
    }

    /**
     * The turret and spin motor, like the TeleOp, on every loop. Reads the Pinpoint first, so the turret
     * can turn back by however much the robot turned (see TagLockAndAutoRpm.update(heading)).
     */
    private void aimUpdate() {
        drive.updatePoseEstimate();
        aim.update(drive.localizer.getPose().heading.toDouble());
    }

    /** Both intake motors always get the same power. */
    private void setIntakePower(double power) {
        intakeLeft.setPower(power);
        intakeRight.setPower(power);
    }

    /** The Driver Hub: what the auto is doing, what it found, and what the turret and spin motor are doing. */
    private void showStatus() {
        telemetry.addData("Step", step);
        telemetry.addData("Shot at the start", startShot);
        telemetry.addData("Start side", startSide == null ? "not looked yet" : startSide);
        telemetry.addData("Shot at the second spot", secondShot);
        telemetry.addData("Second side", secondSide == null ? "not looked yet" : secondSide);
        telemetry.addData("Limelight sees tags", tagsText(aim.tagIdsInView()));
        Pose2d pose = drive.localizer.getPose();
        telemetry.addData("Robot (Road Runner)", "x %.1f  y %.1f  heading %.1f", pose.position.x, pose.position.y,
                Math.toDegrees(pose.heading.toDouble()));
        telemetry.addLine();
        aim.addTelemetry(telemetry);
        telemetry.update();
    }

    private static String tagsText(List<Integer> tags) {
        return tags.isEmpty() ? "none" : tags.toString();
    }
}
