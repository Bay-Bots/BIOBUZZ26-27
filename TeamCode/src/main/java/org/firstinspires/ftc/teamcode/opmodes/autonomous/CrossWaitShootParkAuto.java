package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.opmodes.Flippers;
import org.firstinspires.ftc.teamcode.opmodes.Flippers.Flip;
import org.firstinspires.ftc.teamcode.opmodes.OBTeleOp_Consolidated;
import org.firstinspires.ftc.teamcode.opmodes.PoseStorage;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.PenaltyFarmPlanner.Pose;

import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * The shared code for redAllianceCrossWaitShootPark and blueAllianceCrossWaitShootPark. Not an auto by
 * itself (no @Autonomous): those two programs are this code with the alliance picked.
 *
 * WHAT IT DOES (red numbers; blue is the same turned 180 degrees around the field center)
 *   At INIT both flippers go UP. From START to the end the turret aims at the tags and the spin motor's
 *   speed comes from the tag distance, like the shooting autos (TagLockAndAutoRpm).
 *   1. Drives to the other side, under the HIVE frame like the shooting auto (through (0, -39)), and
 *      stops at SHOOT (-49.7, -23): the shooting auto's second spot, 4" farther from the flower so it
 *      has room to turn.
 *   2. Waits WAIT_SEC (10 s).
 *   3. Turns so the shooter (fixed to the robot: Road Runner's BACK, the TeleOp FRONT) faces our near
 *      CELL (-9.4, -12.5, tags 30-33), the one the shooting auto's second shot uses. Then it shoots:
 *      spins up, waits until the turret is locked on AND the spin motor is up to speed (MAX_AIM_WAIT_SEC
 *      at most), and feeds for FEED_TIME_SEC. It always shoots, even if that CELL is still DOWN.
 *   4. Parks like the park autos: PARK (-21, -57), one corner (one wheel) in our LOADING ZONE. The way
 *      there is checked against the structures (PenaltyFarmPlanner). It always leaves for PARK by
 *      LEAVE_FOR_PARK_BY_SEC (26 s), cutting the shot's waits short if needed.
 *   About 26 seconds in all.
 *
 * Hardware: the same as the shooting autos: the drive and Pinpoint, "intakeLeft" + "intakeRight", the
 * flippers, and through TagLockAndAutoRpm "limelight", "camServo", "spinMotor" and "rgbLight".
 *
 * PLACING THE ROBOT: exactly like the shooting autos. Red: center at (62.3, -11.6), facing +x, motorFront
 * end (the BACK in TeleOp) against the +x wall. Blue: (-62.3, 11.6), facing -x, against the -x wall. Put it
 * down BEFORE you press INIT and keep it still: the Pinpoint zeroes at INIT.
 */
public abstract class CrossWaitShootParkAuto extends LinearOpMode {

    /** true in redAllianceCrossWaitShootPark, false in blueAllianceCrossWaitShootPark. */
    protected abstract boolean isRed();

    // How long it waits on the other side before shooting
    private static final double WAIT_SEC = 10.0;
    // Shooting: the same numbers as the shooting autos
    private static final double MAX_AIM_WAIT_SEC = 4.0;
    private static final double FEED_TIME_SEC = 3.0;
    // It always leaves for PARK by this many seconds after START (the drive there takes about 3 s)
    private static final double LEAVE_FOR_PARK_BY_SEC = 26.0;
    // The intake: the same power as the shooting autos.
    // Which way each intake motor turns: read from OB TeleOp Consolidated, so the auto always spins the
    // intake the same way as the TeleOp. To flip a motor, change it THERE (it changes every program).
    private static final double INTAKE_POWER = 1.0;
    private static final DcMotorSimple.Direction INTAKE_LEFT_DIRECTION  = OBTeleOp_Consolidated.INTAKE_LEFT_DIRECTION;
    private static final DcMotorSimple.Direction INTAKE_RIGHT_DIRECTION = OBTeleOp_Consolidated.INTAKE_RIGHT_DIRECTION;
    // During Init, the Driver Hub warns if the robot moved more than this since INIT
    private static final double MAX_INIT_MOVE_IN = 1.0;
    private static final double MAX_INIT_TURN_DEG = 2.0;

    // Where things are, in RED field coordinates (blue: turned 180 degrees, see field())
    private static final double START_X = 62.3, START_Y = -11.6, START_HEADING_DEG = 0.0;
    private static final double SHOOT_X = -49.7, SHOOT_Y = -23.0, SHOOT_HEADING_DEG = -180.0;
    private static final double CELL_X = -9.4, CELL_Y = -12.5;
    private static final double PARK_X = -21.0, PARK_Y = -57.0, PARK_HEADING_DEG = 0.0;
    // The near CELL's tags: red 30-33, blue 38-41
    private static final int RED_FIRST_TAG = 30, BLUE_FIRST_TAG = 38;

    private boolean red;
    private Pose2d startPose;
    private MecanumDrive drive;
    private TagLockAndAutoRpm aim;
    private DcMotorEx intakeLeft, intakeRight;
    private String step = "";
    private final ElapsedTime autoTimer = new ElapsedTime();   // reset at START: AUTO's 30 s

    @Override
    public void runOpMode() {
        red = isRed();
        startPose = field(START_X, START_Y, START_HEADING_DEG);
        Vector2d cell = field(CELL_X, CELL_Y, 0).position;
        int firstTag = red ? RED_FIRST_TAG : BLUE_FIRST_TAG;
        Pose2d park2d = field(PARK_X, PARK_Y, PARK_HEADING_DEG);
        PenaltyFarmPlanner planner = new PenaltyFarmPlanner(red, pose(park2d));

        drive = new MecanumDrive(hardwareMap, startPose);
        aim = new TagLockAndAutoRpm(hardwareMap, red);
        Flippers flippers = new Flippers(hardwareMap);
        flippers.setFlip(Flip.UP);
        intakeLeft = hardwareMap.get(DcMotorEx.class, "intakeLeft");
        intakeRight = hardwareMap.get(DcMotorEx.class, "intakeRight");
        intakeLeft.setDirection(INTAKE_LEFT_DIRECTION);
        intakeRight.setDirection(INTAKE_RIGHT_DIRECTION);
        for (DcMotorEx m : new DcMotorEx[]{intakeLeft, intakeRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        setIntakePower(0.0);

        // The shooting auto's path to the other side (under the HIVE frame), ending at SHOOT
        Action toOtherSide = drive.actionBuilder(startPose)
                .setTangent(tangent(-135))
                .splineToSplineHeading(field(0, -39, -90), tangent(180))
                .splineToSplineHeading(field(SHOOT_X, SHOOT_Y, SHOOT_HEADING_DEG), tangent(135))
                .build();

        while (opModeInInit()) {
            aim.readCameraOnly();
            drive.updatePoseEstimate();
            telemetry.addLine(String.format(Locale.US, "%s. Is the robot at (%.1f, %.1f), facing %s,",
                    red ? "redAllianceCrossWaitShootPark" : "blueAllianceCrossWaitShootPark",
                    startPose.position.x, startPose.position.y, red ? "+x" : "-x"));
            telemetry.addLine(String.format(Locale.US, "motorFront end (TeleOp BACK) against the %s wall? Press START.",
                    red ? "+x" : "-x"));
            addInitPoseCheck();
            telemetry.addData("Limelight", aim.limelightStatus());
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) {
            aim.stop();
            return;
        }
        autoTimer.reset();

        // 1) Drive to the other side
        follow("Driving to the other side", toOtherSide, 10.0);

        // 2) Wait
        step = String.format(Locale.US, "Waiting %.0f s", WAIT_SEC);
        ElapsedTime wait = new ElapsedTime();
        while (opModeIsActive() && wait.seconds() < WAIT_SEC && secondsBeforeLeaving() > 0) aimUpdate();

        // 3) Face the near CELL and shoot
        aim.lookOnlyFor(firstTag, firstTag + 3);
        Pose2d p = aimUpdate();
        double faceCell = Math.atan2(cell.y - p.position.y, cell.x - p.position.x) + Math.PI;
        follow("Turning so the shooter faces the CELL", drive.actionBuilder(p).turnTo(faceCell).build(), 3.0);
        shootAllBalls();
        aim.lookForAnyTag();

        // 4) Park, one leg at a time, re-planned from where the robot really is
        for (int leg = 0; leg < 10 && opModeIsActive(); leg++) {
            Pose2d begin = aimUpdate();
            Pose now = pose(begin);
            if (planner.atPark(now)) break;
            List<Pose> route = planner.parkRoute(now);
            if (route == null) break;
            Pose next = route.get(0);
            step = String.format(Locale.US, "Parking: leg %d of %d", leg + 1, route.size());
            driveTo(begin, next);
        }

        step = "Done";
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
        while (opModeIsActive()) aimUpdate();   // the turret keeps aiming, like the TeleOp
        setIntakePower(0.0);
        aim.stop();
        PoseStorage.save(drive.localizer.getPose(), red);
    }

    /**
     * Spins up, waits until locked on AND up to speed (MAX_AIM_WAIT_SEC at most), feeds for FEED_TIME_SEC,
     * then turns the intake and spin motor off. Cut short so it leaves for PARK by LEAVE_FOR_PARK_BY_SEC.
     */
    private void shootAllBalls() {
        if (!opModeIsActive()) return;
        step = "Shooting: waiting for locked on + up to speed";
        aim.spinOn();
        ElapsedTime timer = new ElapsedTime();
        aimUpdate();
        while (opModeIsActive() && !(aim.isLocked() && aim.spinAtSpeed())
                && timer.seconds() < MAX_AIM_WAIT_SEC && secondsBeforeLeaving() > FEED_TIME_SEC) {
            aimUpdate();
        }
        step = aim.isLocked() && aim.spinAtSpeed() ? "Shooting" : "Shooting (NOT locked on / up to speed)";
        setIntakePower(INTAKE_POWER);
        timer.reset();
        while (opModeIsActive() && timer.seconds() < FEED_TIME_SEC && secondsBeforeLeaving() > 0) aimUpdate();
        setIntakePower(0.0);
        aim.spinOff();
    }

    /** Straight line to target, turning to its heading on the way (a turn in place if it's already there). */
    private void driveTo(Pose2d begin, Pose target) {
        double dist = Math.hypot(target.x - begin.position.x, target.y - begin.position.y);
        double turn = PenaltyFarmPlanner.wrap(target.h - begin.heading.toDouble());
        Action action;
        if (dist >= 0.5) {
            action = drive.actionBuilder(begin)
                    .strafeToLinearHeading(new Vector2d(target.x, target.y), target.h,
                            new MinVelConstraint(Arrays.asList(drive.defaultVelConstraint,
                                    new TranslationalVelConstraint(PenaltyFarmPlanner.MAX_SPEED_IN_PER_SEC))))
                    .build();
        } else if (Math.abs(turn) >= Math.toRadians(1.0)) {
            action = drive.actionBuilder(begin).turnTo(target.h).build();
        } else {
            return;
        }
        follow(step, action, 2 * PenaltyFarmPlanner.moveSeconds(dist, turn, PenaltyFarmPlanner.MAX_SPEED_IN_PER_SEC) + 1.0);
    }

    /** Runs a Road Runner action with the turret aiming, for maxSec at most, then stops the wheels. */
    private void follow(String what, Action action, double maxSec) {
        step = what;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < maxSec) {
            if (!action.run(new TelemetryPacket())) break;   // reads the Pinpoint and drives
            aimFromLastPose();
        }
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
    }

    /** Reads the Pinpoint, then the turret and spin motor update (like the TeleOp). Returns the pose. */
    private Pose2d aimUpdate() {
        drive.updatePoseEstimate();
        return aimFromLastPose();
    }

    private Pose2d aimFromLastPose() {
        Pose2d p = drive.localizer.getPose();
        aim.update(p.heading.toDouble());
        PoseStorage.save(p, red);
        showStatus();
        return p;
    }

    private double secondsBeforeLeaving() {
        return LEAVE_FOR_PARK_BY_SEC - autoTimer.seconds();
    }

    private void setIntakePower(double power) {
        intakeLeft.setPower(power);
        intakeRight.setPower(power);
    }

    /** A red field pose; for blue, the same turned 180 degrees around the field center. */
    private Pose2d field(double x, double y, double headingDeg) {
        return red ? new Pose2d(x, y, Math.toRadians(headingDeg))
                : new Pose2d(-x, -y, Math.toRadians(headingDeg + 180));
    }

    /** A red path direction (degrees); for blue, turned 180 degrees. */
    private double tangent(double deg) {
        return Math.toRadians(red ? deg : deg + 180);
    }

    private static Pose pose(Pose2d p) {
        return new Pose(p.position.x, p.position.y, p.heading.toDouble());
    }

    private void addInitPoseCheck() {
        GoBildaPinpointDriver.DeviceStatus status = pinpointStatus();
        if (status != GoBildaPinpointDriver.DeviceStatus.READY
                && status != GoBildaPinpointDriver.DeviceStatus.CALIBRATING) {
            telemetry.addLine("!! Pinpoint status " + status + " (should be READY). Check both pod cables.");
        }
        Pose2d pose = drive.localizer.getPose();
        double movedIn = Math.hypot(pose.position.x - startPose.position.x, pose.position.y - startPose.position.y);
        double turnedDeg = Math.toDegrees(pose.heading.minus(startPose.heading));
        if (movedIn > MAX_INIT_MOVE_IN || Math.abs(turnedDeg) > MAX_INIT_TURN_DEG) {
            telemetry.addLine(String.format(Locale.US, "!! Moved %.1f in / turned %.1f deg since INIT.", movedIn, turnedDeg));
            telemetry.addLine("!! Press STOP, put the robot on the start spot, keep it still, INIT again.");
        } else {
            telemetry.addLine("Pinpoint: OK, the robot hasn't moved since INIT.");
        }
    }

    private GoBildaPinpointDriver.DeviceStatus pinpointStatus() {
        return ((PinpointLocalizer) drive.localizer).driver.getDeviceStatus();
    }

    private void showStatus() {
        telemetry.addData("Step", step);
        telemetry.addData("Time", "%.1f s", autoTimer.seconds());
        if (pinpointStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            telemetry.addData("!! Pinpoint", pinpointStatus() + " (not tracking: check the pod cables)");
        }
        aim.addTelemetry(telemetry);
        Pose2d pose = drive.localizer.getPose();
        telemetry.addData("Robot (Road Runner)", "x %.1f  y %.1f  heading %.1f", pose.position.x, pose.position.y,
                Math.toDegrees(pose.heading.toDouble()));
        telemetry.update();
    }
}
