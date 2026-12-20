package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.HolonomicController;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.PoseVelocity2dDual;
import com.acmerobotics.roadrunner.ProfileParams;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Rotation2dDual;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.TimeTrajectory;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TrajectoryBuilderParams;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.Vector2dDual;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.opmodes.Flippers;
import org.firstinspires.ftc.teamcode.opmodes.Flippers.Flip;
import org.firstinspires.ftc.teamcode.opmodes.OBTeleOp_Consolidated;
import org.firstinspires.ftc.teamcode.opmodes.PoseStorage;
import org.firstinspires.ftc.teamcode.opmodes.ShooterRpmTable;

import java.util.Arrays;
import java.util.Locale;

/**
 * The shared code for redAllianceLimelightBroken and blueAllianceLimelightBroken. This file is not an
 * auto by itself (it has no @Autonomous): those two programs are this code with the alliance picked.
 *
 * USE IT WHEN THE LIMELIGHT IS BROKEN. It does the same steps as the shooting autos
 * (redAllianceAndWeAreBetterTeamSoYeah / blueAllianceWeAreGoodTeamSoYeah) WITHOUT the Limelight:
 *   - It never touches the Limelight (it doesn't even look it up), so a broken one can't stop it.
 *   - The camera turret "camServo" (it carries only the Limelight) is parked at TURRET_HOLD_POS (0.32,
 *     where every program starts it) and never moves. The shooter is fixed to the robot, so the whole
 *     ROBOT turns: the shooter side (the TeleOp FRONT) faces the center of our alliance's HIVE all the
 *     time, while driving, waiting and shooting. Road Runner's Pinpoint position says where the HIVE is,
 *     so no camera is needed.
 *   - The spin motor's speed comes from the Pinpoint distance to the CELL it shoots at, through the same
 *     rule as the TeleOp (ShooterRpmTable.autoRpmForFloorDistance: 3800 RPM at 130 cm, 6 RPM per cm).
 *
 * WHAT IT DOES (red numbers; blue is the same turned 180 degrees around the field center)
 *   At INIT both flippers go UP and the turret goes to TURRET_HOLD_POS.
 *   1. Shoots the preloads from START: spins up, waits until the spin motor is up to speed (MAX_AIM_WAIT_SEC
 *      at most), feeds for FEED_TIME_SEC. The robot already faces the HIVE there (within 1 degree).
 *   2. Drives to the second spot (-53.7, -23) through (0, -42), facing the HIVE the whole way.
 *   3. Turns square to the flower on the -x wall (heading -180, like the shooting auto), runs emptyFlower()
 *      (flippers down, back up, slam, intake 5 s; the flippers stay down), backs away from the flower so its
 *      corners clear it, then turns to face the HIVE again.
 *   4. Shoots again only if SHOOT_AT_SECOND_SPOT is true (it is false: see that setting).
 *   5. Drives to the third spot (-44, -56), facing the HIVE, and stays there facing it until the end.
 *   About 24 seconds (26 at most), and every wait has a time limit. With SHOOT_AT_SECOND_SPOT the second
 *   shot gets whatever time is left before LEAVE_FOR_THIRD_SPOT_BY_SEC, so it parks at about 28 s.
 *   It always leaves for the third spot (the PARK) by LEAVE_FOR_THIRD_SPOT_BY_SEC (26 s after START).
 *
 * WHY TWO POINTS MOVED from the shooting auto's path: facing the HIVE turns the robot about 45 degrees
 * (corner first) while it passes the HIVE frame and at the end, and a turned 18" robot sticks out 12.7"
 * instead of 9". So the pass under the frame is at y = -42 instead of -39 (the same ~3" of room from the
 * frame's corners as the shooting auto), and the third spot is (-44, -53.5) instead of (-51, -57)
 * (turned about 45 degrees, only its bottom corner, one wheel, is in the red LOADING ZONE for PARK, so
 * the partner has room).
 *
 * PLACING THE ROBOT: exactly like the shooting auto of the same color (see START_* below and the Init
 * screen). Put it down BEFORE you press INIT and keep it still: the Pinpoint zeroes at INIT.
 *
 * FIELD COORDINATES: inches from the center of the field, as in MeepMeep: +x right, +y up, heading 0
 * faces +x, counter-clockwise is positive. Road Runner's heading is the motorFront end (the intake end,
 * which is the BACK when you drive in TeleOp).
 */
public abstract class LimelightBrokenAuto extends LinearOpMode {

    /** true in redAllianceLimelightBroken, false in blueAllianceLimelightBroken. */
    protected abstract boolean isRed();

    // =====================================================================================
    // CHECK THIS ON THE ROBOT BEFORE THE MATCH
    // =====================================================================================
    // Which way the shooter fires, compared to Road Runner's heading (the motorFront / intake end). The
    // shooter is fixed to the robot; the turret only carries the camera. 180 = it fires out of the other
    // end: the TeleOp FRONT. At START that end faces the HIVE (the motorFront end is against the wall),
    // and the shooting autos shoot from START without turning the robot, so 180 is what they do. Out of
    // the motorFront end would be 0; out of a side, 90 or -90 (90 = to the left of the motorFront end).
    public static final double SHOOTER_FACING_OFFSET_DEG = 180.0;
    // Where the camera turret's servo is parked the whole auto: 0.32, the same INIT position as every
    // other program (the TeleOp's SERVO_START_POS). The turret only carries the Limelight, so this
    // doesn't change where the shots go.
    private static final double TURRET_HOLD_POS = 0.32;

    // =====================================================================================
    // Shooting
    // =====================================================================================
    // The shooting autos only shoot at the second spot if the Limelight SEES the near CELL's tags there
    // (30-33 red, 38-41 blue: that CELL is UP, which happens after the HIVE tips). Without a camera this
    // program can't tell. false (the default): keep the flower's balls for TeleOp, the same thing the
    // shooting autos do when they don't see those tags; shooting at a CELL that is DOWN would waste them.
    // true: always shoot there (worth it if your partner usually tips the HIVE in the first ~15 s).
    private static final boolean SHOOT_AT_SECOND_SPOT = false;
    // Added to the RPM from the distance. Raise it if the shots land short, lower it if they go long.
    private static final double EXTRA_RPM = 0.0;
    // shootAllBalls() waits until the spin motor is up to speed (and the robot faces the HIVE), but never
    // longer than this; then it shoots anyway.
    private static final double MAX_AIM_WAIT_SEC = 3.0;
    // How long the intake feeds the balls into the shooter. Raise it if balls are left over.
    private static final double FEED_TIME_SEC = 3.0;
    // "Facing the HIVE" = within this many degrees. If the robot is farther off than this at a stop, it
    // turns in place first.
    private static final double FACE_TOLERANCE_DEG = 2.0;
    // AUTO is 30 s and the drive to the third spot (the PARK) takes about 2.5 s. The robot always leaves
    // for it by this many seconds after START: a shot's aim wait and feeding are cut short if they would
    // run past it (only possible with SHOOT_AT_SECOND_SPOT).
    private static final double LEAVE_FOR_THIRD_SPOT_BY_SEC = 26.0;

    // =====================================================================================
    // emptyFlower() at the second spot (the same numbers as the shooting autos)
    // =====================================================================================
    private static final double INTAKE_TIME_SEC = 5.0;
    private static final double BACK_UP_IN = 3.0;
    private static final double BACK_UP_POWER = 0.4;
    private static final double BACK_UP_MAX_SEC = 0.5;
    private static final double FLIPPER_DOWN_SEC = 0.75;
    private static final double SLAM_POWER = 0.8;
    private static final double SLAM_TIME_SEC = 1.0;
    // After emptyFlower() it backs this far away from the flower (BACK_UP_MAX_SEC at most), so its corners
    // clear the flower while it turns to face the HIVE.
    private static final double TURN_CLEARANCE_IN = 4.0;

    // =====================================================================================
    // Driving
    // =====================================================================================
    // Paths run at this fraction of Road Runner's top wheel speed: turning to face the HIVE while
    // driving needs some wheel speed too: at 0.8, facing the HIVE while passing under its frame asked the
    // wheels for about 60 in/s, past Road Runner's 50 (the motors saturate and the robot falls behind the
    // path). At 0.7 it's about 52. 1.0 = full speed.
    private static final double PATH_SPEED_FRACTION = 0.7;
    // Safety limits: a path or a turn is stopped after this long, whatever happens.
    private static final double MAX_PATH_SEC = 10.0;
    private static final double MAX_TURN_SEC = 3.0;

    // =====================================================================================
    // Where things are, in RED field coordinates (blue: the same turned 180 degrees, see field())
    // =====================================================================================
    // Start: the same as redAllianceAndWeAreBetterTeamSoYeah (motorFront end against the +x wall)
    private static final double START_X = 62.3, START_Y = -11.6, START_HEADING_DEG = 0.0;
    // The center of the red HIVE (the middle between its two CELLS; the HIVE frame is x -20..20, y -25..25).
    // The shooter side faces this point all the time.
    private static final double HIVE_X = 0.0, HIVE_Y = -12.5;
    // The two red CELLS are 18.8" apart (game manual 9.6.2), one each side of the HIVE center along x.
    //   START-side CELL (+x end, tags 34-37): UP at the start of the match. The manual sets each HIVE with
    //   the CELL that points at a FLOWER DOWN (10.3.1), and the -x CELL points at the -x wall's FLOWER.
    //   FLOWER-side CELL (-x end, tags 30-33): UP once the HIVE has tipped. The second shot goes there.
    // The RPM comes from the distance to the CELL being shot at, because the TeleOp's RPM rule was made
    // with the Limelight's distance to a CELL's tags (not to the HIVE center, 9.4" farther).
    private static final double START_CELL_X = 9.4, FLOWER_CELL_X = -9.4, CELL_Y = -12.5;
    // The path (see "WHY TWO POINTS MOVED" at the top)
    private static final double VIA_X = 0.0, VIA_Y = -42.0;
    private static final double SECOND_X = -53.7, SECOND_Y = -23.0;
    private static final double THIRD_X = -44.0, THIRD_Y = -53.5;
    // emptyFlower() needs the intake square to the flower on the -x wall: the shooting auto's heading
    private static final double FLOWER_HEADING_DEG = -180.0;

    // =====================================================================================
    // Hardware names and settings (the same as the shooting autos and the TeleOp)
    // =====================================================================================
    private static final String TURRET_SERVO_NAME = "camServo";
    // The spin motor: the same settings as TagLockAndAutoRpm (goBILDA 6000 RPM, 28 ticks per turn)
    private static final String SPIN_MOTOR_NAME = "spinMotor";
    private static final double SPIN_TICKS_PER_REV = 28.0;
    private static final double SPIN_MAX_RPM = 6000.0;
    private static final DcMotorSimple.Direction SPIN_DIRECTION = DcMotorSimple.Direction.FORWARD;
    private static final double AT_SPEED_TOLERANCE_RPM = 100.0;
    // The intake: the same power as the shooting autos.
    // Which way each intake motor turns: read from OB TeleOp Consolidated, so the auto always spins the
    // intake the same way as the TeleOp. To flip a motor, change it THERE (it changes every program).
    private static final double INTAKE_POWER = 1.0;
    private static final DcMotorSimple.Direction INTAKE_LEFT_DIRECTION  = OBTeleOp_Consolidated.INTAKE_LEFT_DIRECTION;
    private static final DcMotorSimple.Direction INTAKE_RIGHT_DIRECTION = OBTeleOp_Consolidated.INTAKE_RIGHT_DIRECTION;
    // During Init, the Driver Hub warns if the robot moved more than this since INIT
    private static final double MAX_INIT_MOVE_IN = 1.0;
    private static final double MAX_INIT_TURN_DEG = 2.0;

    // =====================================================================================
    // State
    // =====================================================================================
    private boolean red;
    private Pose2d startPose;
    private Vector2d hiveCenter, startCell, flowerCell;
    private MecanumDrive drive;
    private DcMotorEx spinMotor;              // null if not in the Robot Configuration
    private DcMotorEx intakeLeft, intakeRight; // null if not in the Robot Configuration
    private Servo turretServo;                // null if not in the Robot Configuration
    private Flippers flippers;
    private boolean spinning = false;
    private Vector2d spinCell = null;         // the CELL the spin motor's speed is set for
    private double targetRpm = 0.0;
    private double lastSentRpm = -1.0;
    private final ShooterRpmTable.SpinRamp spinRamp = new ShooterRpmTable.SpinRamp();
    private String step = "";
    private final ElapsedTime autoTimer = new ElapsedTime();   // reset at START: AUTO's 30 s

    @Override
    public void runOpMode() {
        red = isRed();
        startPose = field(START_X, START_Y, START_HEADING_DEG);
        hiveCenter = field(HIVE_X, HIVE_Y);
        startCell = field(START_CELL_X, CELL_Y);
        flowerCell = field(FLOWER_CELL_X, CELL_Y);

        drive = new MecanumDrive(hardwareMap, startPose);

        // The turret: to its hold position, and it stays there. NO Limelight anywhere in this program.
        turretServo = hardwareMap.tryGet(Servo.class, TURRET_SERVO_NAME);
        holdTurret();

        // The spin motor, set up exactly like TagLockAndAutoRpm. FLOAT so it coasts to a stop.
        spinMotor = hardwareMap.tryGet(DcMotorEx.class, SPIN_MOTOR_NAME);
        if (spinMotor != null) {
            spinMotor.setDirection(SPIN_DIRECTION);
            spinMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            spinMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            ShooterRpmTable.applySpinPidf(spinMotor);   // the shared speed control (USE_SPIN_PIDF)
            spinMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            spinMotor.setPower(0.0);
        }

        // The flippers go UP here, like the shooting autos.
        flippers = new Flippers(hardwareMap);
        flippers.setFlip(Flip.UP);

        // The intake: BRAKE so the rollers stop right away.
        intakeLeft = hardwareMap.tryGet(DcMotorEx.class, "intakeLeft");
        intakeRight = hardwareMap.tryGet(DcMotorEx.class, "intakeRight");
        setUpIntake(intakeLeft, INTAKE_LEFT_DIRECTION);
        setUpIntake(intakeRight, INTAKE_RIGHT_DIRECTION);
        setIntakePower(0.0);

        // Build the paths BEFORE start. Every waypoint's heading is the one that faces the HIVE there, and
        // the follower (FaceHiveFollower) keeps the robot facing the HIVE between waypoints too.
        // ============================== PATH START ==============================
        Action toSecondSpot = faceHiveBuilder(startPose)
                // Leave the wall moving down and to the left (-135), like the shooting auto
                .setTangent(tangent(-135))
                // Pass under the HIVE frame at (0, -42), moving toward -x, without stopping
                .splineToSplineHeading(facingHivePose(VIA_X, VIA_Y), tangent(180))
                // Come up to the second spot, arriving moving up and to the left (135), and stop
                .splineToSplineHeading(facingHivePose(SECOND_X, SECOND_Y), tangent(135))
                .build();
        Action toThirdSpot = faceHiveBuilder(facingHivePose(SECOND_X, SECOND_Y))
                // Leave moving down and to the right (-45), away from the flower, like the shooting auto
                .setTangent(tangent(-45))
                // To the third spot, arriving moving toward the -y wall (-90)
                .splineToLinearHeading(facingHivePose(THIRD_X, THIRD_Y), tangent(-90))
                .build();
        // =============================== PATH END ===============================

        while (opModeInInit()) {
            drive.updatePoseEstimate();
            holdTurret();
            telemetry.addLine(getClass().getSimpleName() + " (NO LIMELIGHT: it is never used).");
            telemetry.addLine(String.format(Locale.US, "Is the robot at (%.1f, %.1f), facing %s, with its",
                    startPose.position.x, startPose.position.y, red ? "+x" : "-x"));
            telemetry.addLine(String.format(Locale.US, "motorFront end (the BACK in TeleOp) against the %s wall?",
                    red ? "+x" : "-x"));
            telemetry.addLine("The shooter (fixed to the robot) fires " + shooterDirectionText() + ":");
            telemetry.addLine("the robot turns so that side faces the HIVE. Camera turret parked, not used.");
            addInitPoseCheck();
            if (turretServo == null) telemetry.addLine("!! No \"" + TURRET_SERVO_NAME + "\" in the Robot Configuration.");
            if (spinMotor == null) telemetry.addLine("!! No \"" + SPIN_MOTOR_NAME + "\": it will drive and park, no shots.");
            if (intakeLeft == null || intakeRight == null) telemetry.addLine("!! \"intakeLeft\" or \"intakeRight\" is missing.");
            if (!flippers.bothConfigured()) telemetry.addLine("!! \"flipperLeft\" or \"flipperRight\" is missing.");
            if (!flippers.allSaved()) telemetry.addLine(flippers.notSavedWarning());
            telemetry.addData("Shoot at the second spot", SHOOT_AT_SECOND_SPOT);
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) {
            stopEverything();
            return;
        }
        autoTimer.reset();   // AUTO's 30 s start now

        // 1) Shoot the preloads from START into the START-side CELL (UP at the start of the match).
        shootAllBalls("First shot", startCell);

        // 2) To the second spot, facing the HIVE the whole way.
        followPath("Driving to the second spot (facing the HIVE)", toSecondSpot);

        // 3) Square up to the flower, empty it, back away from it (so the corners clear it while
        //    turning), then face the HIVE again.
        turnTo("Squaring up to the flower", Math.toRadians(fieldHeadingDeg(FLOWER_HEADING_DEG)));
        emptyFlower();
        backAwayFromFlower();
        turnTo("Turning to face the HIVE", faceHiveHeading(currentPosition()));

        // 4) Shoot again only if SHOOT_AT_SECOND_SPOT (no camera to check the CELL; see that setting).
        if (SHOOT_AT_SECOND_SPOT) {
            shootAllBalls("Second shot", flowerCell);
        }

        // 5) To the third spot, facing the HIVE, then stay there facing it until the end.
        followPath("Driving to the third spot (facing the HIVE)", toThirdSpot);
        turnTo("At the third spot: facing the HIVE", faceHiveHeading(currentPosition()));
        step = "Done: parked, facing the HIVE";
        while (opModeIsActive()) {
            update();
        }
        stopEverything();
    }

    // =====================================================================================
    // The steps
    // =====================================================================================

    /**
     * Shoots everything that's loaded, at the CELL given (its distance sets the RPM):
     *   1. Starts the spin motor, and turns the robot to face the HIVE if it's more than
     *      FACE_TOLERANCE_DEG off.
     *   2. Waits until the spin motor is up to speed (MAX_AIM_WAIT_SEC at most; then it shoots anyway).
     *   3. Feeds the balls with the intake for FEED_TIME_SEC, then stops the intake and the spin motor.
     */
    private void shootAllBalls(String name, Vector2d cell) {
        if (!opModeIsActive()) return;
        if (spinMotor == null) {
            step = name + ": skipped, no spin motor";
            return;
        }

        // 1) Spin up (it spins up while the robot turns)
        spinOn(cell);
        turnTo(name + ": turning to face the HIVE", faceHiveHeading(currentPosition()));

        // 2) Wait for the speed
        step = name + ": waiting for the spin motor";
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !(spinAtSpeed() && facingHive()) && timer.seconds() < MAX_AIM_WAIT_SEC
                && secondsBeforeLeaving() > FEED_TIME_SEC) {
            update();
        }
        step = String.format(Locale.US, "%s: shooting (%s after %.1f s)", name,
                spinAtSpeed() ? "up to speed" : "NOT up to speed", timer.seconds());

        // 3) Feed, then stop
        setIntakePower(INTAKE_POWER);
        timer.reset();
        while (opModeIsActive() && timer.seconds() < FEED_TIME_SEC && secondsBeforeLeaving() > 0.0) {
            update();
        }
        setIntakePower(0.0);
        spinOff();
    }

    /**
     * The same as the shooting autos' emptyFlower(), facing the flower (squared up before this):
     * flippers DOWN, back up BACK_UP_IN, wait for the flippers, slam forward at SLAM_POWER for
     * SLAM_TIME_SEC, run the intake for INTAKE_TIME_SEC. The flippers stay DOWN.
     */
    private void emptyFlower() {
        if (!opModeIsActive()) return;

        step = "emptyFlower(): flippers down, backing up";
        flippers.setFlip(Flip.DOWN);
        ElapsedTime sinceFlippersDown = new ElapsedTime();

        Vector2d from = currentPosition();
        ElapsedTime timer = new ElapsedTime();
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(-BACK_UP_POWER, 0.0), 0.0));
        while (opModeIsActive() && timer.seconds() < BACK_UP_MAX_SEC
                && currentPosition().minus(from).norm() < BACK_UP_IN) {
            update();
        }
        stopDrive();

        step = "emptyFlower(): waiting for the flippers to be all the way down";
        while (opModeIsActive() && sinceFlippersDown.seconds() < FLIPPER_DOWN_SEC) {
            update();
        }

        if (!opModeIsActive()) return;
        step = "emptyFlower(): slamming forward";
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(SLAM_POWER, 0.0), 0.0));
        timer.reset();
        while (opModeIsActive() && timer.seconds() < SLAM_TIME_SEC) {
            update();
        }
        stopDrive();

        step = "emptyFlower(): running the intake";
        setIntakePower(INTAKE_POWER);
        timer.reset();
        while (opModeIsActive() && timer.seconds() < INTAKE_TIME_SEC) {
            update();
        }
        setIntakePower(0.0);
        // The flippers STAY DOWN after the flower is emptied (they used to go back up here). They go UP
        // again at the next INIT (this auto's or the TeleOp's).
    }

    /** Backs straight away from the flower TURN_CLEARANCE_IN (BACK_UP_MAX_SEC at most), then stops. */
    private void backAwayFromFlower() {
        if (!opModeIsActive()) return;
        step = "Backing away from the flower, to turn";
        Vector2d from = currentPosition();
        ElapsedTime timer = new ElapsedTime();
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(-BACK_UP_POWER, 0.0), 0.0));
        while (opModeIsActive() && timer.seconds() < BACK_UP_MAX_SEC
                && currentPosition().minus(from).norm() < TURN_CLEARANCE_IN) {
            update();
        }
        stopDrive();
    }

    /** Seconds until the robot must leave for the third spot (LEAVE_FOR_THIRD_SPOT_BY_SEC after START). */
    private double secondsBeforeLeaving() {
        return LEAVE_FOR_THIRD_SPOT_BY_SEC - autoTimer.seconds();
    }

    /** Turns in place to a field heading (radians), if it's more than FACE_TOLERANCE_DEG off. Two tries. */
    private void turnTo(String what, double headingRad) {
        for (int attempt = 0; attempt < 2 && opModeIsActive(); attempt++) {
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            if (Math.abs(Math.toDegrees(Rotation2d.exp(headingRad).minus(pose.heading))) <= FACE_TOLERANCE_DEG) {
                return;
            }
            runAction(what, drive.actionBuilder(pose).turnTo(headingRad).build(), MAX_TURN_SEC);
        }
    }

    /** Follows a path built with faceHiveBuilder (the robot faces the HIVE the whole way). */
    private void followPath(String what, Action path) {
        runAction(what, path, MAX_PATH_SEC);
    }

    /** Runs a Road Runner action until it's done, the auto is stopped, or maxSec. Then stops the wheels. */
    private void runAction(String what, Action action, double maxSec) {
        if (!opModeIsActive()) return;
        step = what;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < maxSec) {
            if (!action.run(new TelemetryPacket())) break;   // the action reads the Pinpoint itself
            background();
        }
        stopDrive();
    }

    // =====================================================================================
    // Facing the HIVE while driving
    // =====================================================================================

    /** A path builder like drive.actionBuilder, but its paths are followed by FaceHiveFollower. */
    private TrajectoryActionBuilder faceHiveBuilder(Pose2d beginPose) {
        VelConstraint velConstraint = new MinVelConstraint(Arrays.asList(
                drive.kinematics.new WheelVelConstraint(MecanumDrive.PARAMS.maxWheelVel * PATH_SPEED_FRACTION),
                new AngularVelConstraint(MecanumDrive.PARAMS.maxAngVel)));
        return new TrajectoryActionBuilder(
                turn -> drive.new TurnAction(turn),
                FaceHiveFollower::new,
                new TrajectoryBuilderParams(1e-6, new ProfileParams(0.25, 0.1, 1e-2)),
                beginPose, 0.0,
                drive.defaultTurnConstraints,
                velConstraint, drive.defaultAccelConstraint);
    }

    /**
     * MecanumDrive.FollowTrajectoryAction (Road Runner's path follower) with one change: the heading it
     * steers to is not the path's heading but the one that points the shooter side at the HIVE center from
     * where the robot should be right now. The turning speed needed to keep facing it (feedforward) comes
     * with it, so the robot turns smoothly instead of lagging behind.
     */
    private final class FaceHiveFollower implements Action {
        private final TimeTrajectory trajectory;
        private double beginSec = -1;

        FaceHiveFollower(TimeTrajectory trajectory) {
            this.trajectory = trajectory;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            double nowSec = System.nanoTime() * 1e-9;
            if (beginSec < 0) beginSec = nowSec;
            double t = nowSec - beginSec;
            if (t >= trajectory.duration) {
                stopDrive();
                return false;
            }

            Pose2dDual<Time> onPath = trajectory.get(t);
            Pose2dDual<Time> target = new Pose2dDual<>(onPath.position,
                    faceHiveHeading(onPath.position, onPath.heading));

            PoseVelocity2d robotVelRobot = drive.updatePoseEstimate();
            MecanumDrive.Params P = MecanumDrive.PARAMS;
            PoseVelocity2dDual<Time> command = new HolonomicController(
                    P.axialGain, P.lateralGain, P.headingGain,
                    P.axialVelGain, P.lateralVelGain, P.headingVelGain)
                    .compute(target, drive.localizer.getPose(), robotVelRobot);

            MecanumKinematics.WheelVelocities<Time> wheelVels = drive.kinematics.inverse(command);
            double voltage = drive.voltageSensor.getVoltage();
            MotorFeedforward feedforward = new MotorFeedforward(P.kS, P.kV / P.inPerTick, P.kA / P.inPerTick);
            drive.leftFront.setPower(feedforward.compute(wheelVels.leftFront) / voltage);
            drive.leftBack.setPower(feedforward.compute(wheelVels.leftBack) / voltage);
            drive.rightBack.setPower(feedforward.compute(wheelVels.rightBack) / voltage);
            drive.rightFront.setPower(feedforward.compute(wheelVels.rightFront) / voltage);
            return true;
        }

        @Override
        public void preview(@NonNull Canvas fieldOverlay) {
        }
    }

    /**
     * The heading (with its turning speed and acceleration) that points the shooter side at the HIVE
     * center from this spot on the path. Falls back to the path's own heading within 6" of the HIVE
     * center, where the direction would jump around (the paths never go that close).
     */
    private Rotation2dDual<Time> faceHiveHeading(Vector2dDual<Time> position, Rotation2dDual<Time> pathHeading) {
        Vector2dDual<Time> toHive = Vector2dDual.<Time>constant(hiveCenter, position.x.size()).minus(position);
        DualNum<Time> distance = toHive.norm();
        if (distance.value() < 6.0) return pathHeading;
        Rotation2dDual<Time> towardHive = new Rotation2dDual<>(toHive.x.div(distance), toHive.y.div(distance));
        return towardHive.times(Rotation2d.exp(Math.toRadians(-SHOOTER_FACING_OFFSET_DEG)));
    }

    /** The field heading (radians) that points the shooter side at the HIVE center from this spot. */
    private double faceHiveHeading(Vector2d position) {
        return Math.atan2(hiveCenter.y - position.y, hiveCenter.x - position.x)
                - Math.toRadians(SHOOTER_FACING_OFFSET_DEG);
    }

    /** A path waypoint (given in red coordinates) with the heading that faces the HIVE from there. */
    private Pose2d facingHivePose(double redX, double redY) {
        Vector2d position = field(redX, redY);
        return new Pose2d(position, faceHiveHeading(position));
    }

    private boolean facingHive() {
        double errorDeg = Math.toDegrees(Rotation2d.exp(faceHiveHeading(currentPosition()))
                .minus(drive.localizer.getPose().heading));
        return Math.abs(errorDeg) <= FACE_TOLERANCE_DEG;
    }

    // =====================================================================================
    // Red -> this alliance. Blue is red turned 180 degrees around the field center:
    // (x, y, heading) -> (-x, -y, heading + 180), and every direction + 180.
    // =====================================================================================
    private Vector2d field(double redX, double redY) {
        return red ? new Vector2d(redX, redY) : new Vector2d(-redX, -redY);
    }

    private Pose2d field(double redX, double redY, double redHeadingDeg) {
        return new Pose2d(field(redX, redY), Math.toRadians(fieldHeadingDeg(redHeadingDeg)));
    }

    private double fieldHeadingDeg(double redDeg) {
        return red ? redDeg : redDeg + 180.0;
    }

    /** A path direction given in red degrees, for this alliance, in radians. */
    private double tangent(double redDeg) {
        return Math.toRadians(fieldHeadingDeg(redDeg));
    }

    // =====================================================================================
    // Spin motor, intake, turret
    // =====================================================================================
    private void spinOn(Vector2d cell) {
        spinCell = cell;
        spinning = true;
        updateSpinMotor();
    }

    private void spinOff() {
        spinning = false;
        updateSpinMotor();
    }

    /** RPM from the Pinpoint floor distance (inches) to the CELL, through the TeleOp's rule. */
    private double rpmForCell(Vector2d cell) {
        double inches = currentPosition().minus(cell).norm();
        return Range.clip(ShooterRpmTable.autoRpmForFloorDistance(inches) + EXTRA_RPM, 0.0, SPIN_MAX_RPM);
    }

    private void updateSpinMotor() {
        if (spinMotor == null) return;
        if (!spinning || spinCell == null) {
            targetRpm = 0.0;
            if (lastSentRpm != 0.0) spinMotor.setPower(0.0);   // coast, like TagLockAndAutoRpm
            lastSentRpm = 0.0;
            spinRamp.stop();
            return;
        }
        targetRpm = rpmForCell(spinCell);
        // Rises gradually to the target (ShooterRpmTable.SPIN_RAMP_RPM_PER_SEC), so it doesn't overshoot
        double sendRpm = spinRamp.next(targetRpm, spinMotor.getVelocity() * 60.0 / SPIN_TICKS_PER_REV);
        if (Math.abs(sendRpm - lastSentRpm) > 5.0) {             // only send a real change
            spinMotor.setVelocity(sendRpm * SPIN_TICKS_PER_REV / 60.0);
            lastSentRpm = sendRpm;
        }
    }

    private double spinRpm() {
        return spinMotor == null ? 0.0 : spinMotor.getVelocity() * 60.0 / SPIN_TICKS_PER_REV;
    }

    private boolean spinAtSpeed() {
        return spinning && spinMotor != null && Math.abs(spinRpm() - targetRpm) <= AT_SPEED_TOLERANCE_RPM;
    }

    private void setUpIntake(DcMotorEx motor, DcMotorSimple.Direction direction) {
        if (motor == null) return;
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void setIntakePower(double power) {
        if (intakeLeft != null) intakeLeft.setPower(power);
        if (intakeRight != null) intakeRight.setPower(power);
    }

    private void holdTurret() {
        if (turretServo != null) turretServo.setPosition(TURRET_HOLD_POS);
    }

    private void stopDrive() {
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
    }

    private void stopEverything() {
        stopDrive();
        setIntakePower(0.0);
        spinOff();
        PoseStorage.save(drive.localizer.getPose(), red);
    }

    // =====================================================================================
    // Every loop
    // =====================================================================================

    /** One loop while not following a path: reads the Pinpoint, then background(). */
    private void update() {
        drive.updatePoseEstimate();
        background();
    }

    /** Every loop: the spin motor's speed, the pose for the TeleOp, and the Driver Hub. */
    private void background() {
        updateSpinMotor();
        PoseStorage.save(drive.localizer.getPose(), red);
        showStatus();
    }

    private Vector2d currentPosition() {
        return drive.localizer.getPose().position;
    }

    private String shooterDirectionText() {
        if (Math.abs(SHOOTER_FACING_OFFSET_DEG - 180.0) < 1.0) return "out the TeleOp FRONT (away from the wall)";
        if (Math.abs(SHOOTER_FACING_OFFSET_DEG) < 1.0) return "out the motorFront end (toward the wall)";
        return String.format(Locale.US, "%.0f deg from the motorFront end", SHOOTER_FACING_OFFSET_DEG);
    }

    private GoBildaPinpointDriver.DeviceStatus pinpointStatus() {
        return ((PinpointLocalizer) drive.localizer).driver.getDeviceStatus();
    }

    /** During Init: where the Pinpoint says the robot is, and a warning if it moved since INIT. */
    private void addInitPoseCheck() {
        GoBildaPinpointDriver.DeviceStatus status = pinpointStatus();
        if (status != GoBildaPinpointDriver.DeviceStatus.READY
                && status != GoBildaPinpointDriver.DeviceStatus.CALIBRATING) {
            telemetry.addLine("!! Pinpoint status " + status + " (should be READY).");
            telemetry.addLine("!! Check both odometry pod cables. Don't START like this.");
        }
        Pose2d pose = drive.localizer.getPose();
        double movedIn = pose.position.minus(startPose.position).norm();
        double turnedDeg = Math.toDegrees(pose.heading.minus(startPose.heading));
        telemetry.addData("Pinpoint", "x %.1f  y %.1f  heading %.1f (should be %.1f, %.1f, %.1f)",
                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()),
                startPose.position.x, startPose.position.y, Math.toDegrees(startPose.heading.toDouble()));
        if (movedIn > MAX_INIT_MOVE_IN || Math.abs(turnedDeg) > MAX_INIT_TURN_DEG) {
            telemetry.addLine(String.format(Locale.US, "!! Moved %.1f in / turned %.1f deg since INIT.", movedIn, turnedDeg));
            telemetry.addLine("!! Press STOP, put the robot on the start spot,");
            telemetry.addLine("!! keep it still and press INIT again. Don't START like this.");
        } else {
            telemetry.addLine("Pinpoint: OK, the robot hasn't moved since INIT.");
        }
    }

    private void showStatus() {
        telemetry.addData("Step", step);
        if (pinpointStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            telemetry.addData("!! Pinpoint", pinpointStatus() + " (not tracking: check the pod cables)");
        }
        Pose2d pose = drive.localizer.getPose();
        telemetry.addData("Robot (Road Runner)", "x %.1f  y %.1f  heading %.1f", pose.position.x, pose.position.y,
                Math.toDegrees(pose.heading.toDouble()));
        telemetry.addData("HIVE", "%.0f in away, facing it %s", pose.position.minus(hiveCenter).norm(),
                facingHive() ? "YES" : "no (turning)");
        telemetry.addData("Spin RPM", "%.0f (target %.0f%s)", spinRpm(), targetRpm, spinning ? "" : ", off");
        telemetry.addData("Flippers", flippers.getFlip());
        telemetry.update();
    }
}
