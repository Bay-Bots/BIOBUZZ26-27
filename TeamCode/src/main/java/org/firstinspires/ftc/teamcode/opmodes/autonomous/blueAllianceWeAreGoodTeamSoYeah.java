package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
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

import java.util.List;
import java.util.Locale;

/**
 * blueAllianceWeAreGoodTeamSoYeah: the BLUE copy of redAllianceAndWeAreBetterTeamSoYeah. Every pose,
 * heading and path direction is the red one turned 180 degrees around the field center ((x, y, heading)
 * -> (-x, -y, heading + 180)), because the field is the same turned around for blue. The robot-relative
 * steps (emptyFlower(), the slam, the flippers, the intake) are identical. It shoots, reads the AprilTags
 * with the Limelight (blue tags 38-45), and splines across the field, passing the center structure on
 * its +y side.
 *
 * WHAT IT DOES
 *   From START to the end, the turret aims at the tags, the same as OB TeleOp Consolidated (see
 *   TagLockAndAutoRpm). The spin motor's speed is the auto RPM, like the TeleOp's: from the floor
 *   distance (3800 RPM at 130 cm, 6 RPM more per cm farther and 6 less per cm closer), and 3800 RPM
 *   until the Limelight has measured a distance. At INIT both flippers go UP.
 *   1.  The turret starts aiming at START.
 *   2.  shootAllBalls(): the spin motor starts, and it waits until the turret is locked on (green
 *       light) AND the spin motor is up to speed. The robot doesn't move while it waits.
 *   3.  Then it shoots: the intake feeds the balls into the shooter for FEED_TIME_SEC, then the spin
 *       motor and the intake stop.
 *   4.  It splines to the second spot (53.7, 23), through (0, 39) past the center structure.
 *   5.  emptyFlower(): flippers DOWN, backs up a little, waits until the flippers are all the way
 *       down, drives forward into the flower on the +x wall at SLAM_POWER (0.8) for SLAM_TIME_SEC (1 s),
 *       and runs the intake for 5 seconds. The flippers stay DOWN.
 *   6.  getSecondSide(): the Limelight looks for up to 2 seconds. Any tag 38-41 = UP, otherwise DOWN.
 *   7-9. If UP: backs away from the flower, turns in place so the shooter faces that CELL (squared up
 *       to the flower it points about 13 degrees beside it: the shooter is fixed to the robot, only the
 *       camera is on the turret), and shootAllBalls() again (aim, wait for locked + up to speed, shoot).
 *   10. It splines to the third spot (51, 57), and keeps aiming until the end. It parks with only one
 *       corner (one wheel) in the LOADING ZONE, so the partner has room.
 *   With both shots it takes about 25 seconds. It always leaves for the third spot (the PARK) by
 *   LEAVE_FOR_THIRD_SPOT_BY_SEC (26 s after START), cutting the second shot's waits short if needed.
 *   (Without that, the slowest case parked at about 31 s, after AUTO had ended.)
 *
 *   Start   (-62.3, 11.6)   heading 180    front against the -x wall
 *   Via     (0, 39)         heading 90     past the center structure (+y side), without stopping
 *   Second  (53.7, 23)      heading 0      facing the +x wall, and stops
 *   Third   (51, 57)        heading 90     facing the +y wall
 *
 * It uses OB TeleOp Consolidated's parts, with the same names and settings: the drive and the Pinpoint
 * (Road Runner), the intake "intakeLeft" + "intakeRight", and, through TagLockAndAutoRpm, the Limelight
 * "limelight", the turret servo "camServo", the spin motor "spinMotor" and the RGB light "rgbLight".
 * Plus the two flipper servos, "flipperLeft" and "flipperRight" (add them to the Robot Configuration).
 * Their UP and DOWN positions are the ones saved with the Flipper Position Setup TeleOp (see Flippers.java),
 * shared with OB TeleOp Consolidated (X flips them there).
 * During Init, the Driver Hub lists the tags the camera sees. The turret starts aiming at START.
 *
 * Run it only AFTER Road Runner is tuned (see ROADRUNNER_GUIDE.md). It launches anything that is loaded.
 *
 * FIELD COORDINATES: inches from the center of the field, the same as the MeepMeep window: +x is to the
 * right, +y is up, heading 0 faces +x and positive angles turn counter-clockwise. The field runs from -72
 * to +72. MeepMeepTesting.java has the red paths; these are the same paths turned 180 degrees.
 *
 * PLACING THE ROBOT: its center goes at (-62.3, 11.6), facing -x: 9.7" from the -x wall, so an 18" robot
 * has its front (the motorFront end) right against that wall, and 11.6" toward +y from the middle of the
 * field. Road Runner's front is the motorFront end, which is the BACK when you drive in TeleOp. If the
 * TeleOp front is against the wall instead, the whole path comes out turned around.
 * Put the robot down BEFORE you press INIT and keep it still: the Pinpoint zeroes at INIT. During Init,
 * the Driver Hub warns you if the robot moved or turned after INIT.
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
@Autonomous(name = "blueAllianceWeAreGoodTeamSoYeah", group = "Road Runner", preselectTeleOp = "OB TeleOp Consolidated")
public class blueAllianceWeAreGoodTeamSoYeah extends LinearOpMode {

    // Where the robot starts, in field coordinates: the red START_POSE turned 180 degrees.
    public static final Pose2d START_POSE = new Pose2d(-62.3, 11.6, Math.toRadians(180));

    // This program is for the blue alliance (handed to the TeleOp through PoseStorage).
    private static final boolean IS_RED = false;

    // shootAllBalls() waits until the turret is locked on (green light) AND the spin motor is up to
    // speed, then feeds the balls for FEED_TIME_SEC. If it's still not both after MAX_AIM_WAIT_SEC, it
    // shoots anyway, so the auto never gets stuck here and never drives off with the balls still loaded
    // (the Driver Hub then says "NOT locked" or "NOT up to speed"). The robot doesn't move until the
    // feeding is done.
    private static final double MAX_AIM_WAIT_SEC = 4.0;
    // How long the intake feeds the balls into the shooter. Raise it if balls are left over.
    private static final double FEED_TIME_SEC = 3.0;
    // How long emptyFlower() runs the intake at the second spot
    private static final double INTAKE_TIME_SEC = 5.0;

    // AUTO is 30 s and the drive to the third spot (the PARK) takes about 2.3 s. The robot always leaves
    // for it by this many seconds after START: the second shot's aim wait and feeding are cut short if
    // they would run past it. Without this, the slowest case (both shots waiting the full
    // MAX_AIM_WAIT_SEC) got to the third spot at about 31 s, after AUTO had ended: no PARK points.
    private static final double LEAVE_FOR_THIRD_SPOT_BY_SEC = 26.0;
    // Before the second shot it backs this far away from the flower (BACK_UP_MAX_SEC at most), so its
    // corners clear the flower while it turns to face the CELL.
    private static final double TURN_CLEARANCE_IN = 4.0;
    // The shooter is fixed to the robot, so before the second shot the robot turns (about 13 degrees)
    // to face the CELL. Set this to false to shoot from the second spot without turning, the way this
    // auto did before Dec 18.
    private static final boolean TURN_TO_FACE_CELL_FOR_SECOND_SHOT = true;

    // emptyFlower() at the second spot. There, Road Runner's front (the motorFront end, the BACK in
    // TeleOp) faces the flower on the +x wall, about 4 in away, so "forward" is toward the flower.
    private static final double BACK_UP_IN = 3.0;         // "back a little": how far it backs up, inches
    private static final double BACK_UP_POWER = 0.4;      // drive power while backing up (0 to 1)
    private static final double BACK_UP_MAX_SEC = 0.5;    // it stops backing up after this long anyway
    // How long the flippers take to get all the way DOWN. A servo can't report where it is, so the
    // slam waits until this long after the flippers were told to go down (it backs up in the meantime).
    // Raise it if the flippers are still moving when the slam starts.
    private static final double FLIPPER_DOWN_SEC = 0.75;
    // Drive power for the slam (1 = full). 1.0 hit the flower too fast and 0.5 was too soft to release
    // the balls, so 0.8. Raise it if the flower doesn't empty, lower it if it hits too hard.
    private static final double SLAM_POWER = 0.8;
    // How long it drives forward for the slam. At 0.8 power it reaches the flower in under half a
    // second; the rest of the time it keeps pushing against it.
    private static final double SLAM_TIME_SEC = 1.0;

    // The flippers: two servos, "flipperLeft" and "flipperRight" in the Robot Configuration.
    //   flip UP:   both at their UP positions. They go there at INIT.
    //   flip DOWN: both at their DOWN positions.
    // Set the four positions with the Flipper Position Setup TeleOp: it saves them on the Control Hub, and
    // this auto and OB TeleOp Consolidated both read them at INIT (see Flippers.java), so they are set once.

    // The longest getSecondSide() looks for tags. It stops early once it sees a tag from the row it's
    // looking for, because the answer is UP then.
    private static final double LOOK_TIME_SEC = 2.0;

    // The tags that mean UP at the second spot (red's 30-33 turned around: the blue CELL nearest the
    // second spot)
    private static final int SECOND_UP_FIRST_TAG = 38, SECOND_UP_LAST_TAG = 41; // getSecondSide()
    // The center of the CELL with those tags: the FLOWER-side CELL of our HIVE, 9.4" along x from the HIVE
    // center (0, 12.5) (the same spot LimelightBrokenAuto uses). The shooter is fixed to the robot, so before
    // the second shot the robot turns until the shooter (Road Runner's BACK) faces this point.
    private static final Vector2d SECOND_CELL = new Vector2d(9.4, 12.5);

    // The intake: +INTAKE_POWER must pull the balls in and feed them into the shooter (the same as RT
    // in the TeleOp).
    // Which way each intake motor turns: read from OB TeleOp Consolidated, so the auto always spins the
    // intake the same way as the TeleOp. To flip a motor, change it THERE (it changes every program).
    private static final double INTAKE_POWER = 1.0;
    private static final DcMotorSimple.Direction INTAKE_LEFT_DIRECTION  = OBTeleOp_Consolidated.INTAKE_LEFT_DIRECTION;
    private static final DcMotorSimple.Direction INTAKE_RIGHT_DIRECTION = OBTeleOp_Consolidated.INTAKE_RIGHT_DIRECTION;

    // During Init, the Driver Hub warns if the Pinpoint says the robot moved more than this many inches,
    // or turned more than this many degrees, since INIT. Road Runner would then follow the whole path
    // from the wrong spot or turned.
    private static final double MAX_INIT_MOVE_IN = 1.0;
    private static final double MAX_INIT_TURN_DEG = 2.0;

    public enum Side { UP, DOWN }

    private Side secondSide = null;  // null = hasn't looked yet

    private MecanumDrive drive;
    private TagLockAndAutoRpm aim;  // the turret tag lock and the spin motor, as in the TeleOp
    private DcMotorEx intakeLeft, intakeRight;
    private Flippers flippers;      // the two flipper servos (see Flippers.java)
    private String step = "";       // what the auto is doing, for the Driver Hub
    private final ElapsedTime autoTimer = new ElapsedTime();   // reset at START: AUTO's 30 s

    @Override
    public void runOpMode() {
        drive = new MecanumDrive(hardwareMap, START_POSE);
        // The turret goes to its start position (0.32) here, like the TeleOp's Init
        // The Limelight starts here too, without waiting for it (see LimelightLink). The spin motor's speed
        // comes from the distance (the auto RPM), like the TeleOp's.
        aim = new TagLockAndAutoRpm(hardwareMap, false);   // false = blue: tags 38-45

        // The flippers go UP here. If they aren't in the Robot Configuration, the auto still runs
        // without them, and the Init screen says so.
        flippers = new Flippers(hardwareMap);
        flippers.setFlip(Flip.UP);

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
        // Start -> second spot, past the center structure (on its +y side).
        Action toSecondSpot = drive.actionBuilder(START_POSE)
                // 1) Leave the wall moving up and to the right (45): away from the wall the robot faces,
                //    and toward the gap past the center structure (red: -135).
                .setTangent(Math.toRadians(45))
                // 2) Go past the center structure, through (0, 39), moving toward +x (the last 0). The
                //    robot faces 90 there, so it turns clockwise (right) the whole way from 180 to 0, like
                //    red. It keeps moving into the next spline. A lower y (like 38) passes closer to the
                //    center structure, a higher one (like 43) farther away; 37 or lower hits it (red: -39).
                .splineToSplineHeading(new Pose2d(0, 39, Math.toRadians(90)), Math.toRadians(0))
                // 3) Come to the second spot (53.7, 23), facing 0, arriving moving down and to the
                //    right (-45). It stops there (red: (-53.7, -23), -180, 135).
                .splineToSplineHeading(new Pose2d(53.7, 23, Math.toRadians(0)), Math.toRadians(-45))
                .build();

        // Second spot -> third spot.
        Action toThirdSpot = drive.actionBuilder(new Pose2d(53.7, 23, Math.toRadians(0)))
                // 4) Leave moving up and to the left (135), away from the wall element in front of the
                //    robot (red: -45).
                .setTangent(Math.toRadians(135))
                // 5) Spline to the third spot (51, 57), turning counter-clockwise from 0 to 90 on
                //    the way. It gets there moving toward +y (the last 90), front first.
                .splineToLinearHeading(new Pose2d(51, 57, Math.toRadians(90)), Math.toRadians(90))
                .build();
        // =============================== PATH END ===============================

        // Until START: show what the camera sees, and check that the robot hasn't moved since INIT.
        // Nothing moves until START.
        while (opModeInInit()) {
            aim.readCameraOnly();
            drive.updatePoseEstimate();
            telemetry.addLine("blueAllianceWeAreGoodTeamSoYeah. Is the robot at (-62.3, 11.6), facing -x,");
            telemetry.addLine("with its motorFront end (the BACK in TeleOp) against the -x wall? Press START.");
            addInitPoseCheck();
            if (!flippers.bothConfigured()) {
                telemetry.addLine("!! \"flipperLeft\" and \"flipperRight\" must both be in the Robot");
                telemetry.addLine("!! Configuration. Missing ones are skipped in emptyFlower().");
            }
            if (!flippers.allSaved()) telemetry.addLine(flippers.notSavedWarning());
            telemetry.addData("Limelight", aim.limelightStatus());
            telemetry.addData("Limelight sees tags", tagsText(aim.tagIdsInView()));
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) {
            aim.stop();
            return;
        }
        autoTimer.reset();   // AUTO's 30 s start now

        // 1) The turret aims from here to the end: every loop below calls aimUpdate().
        // 2-3) Wait until locked on and up to speed, then shoot. shootAllBalls() turns the motors off
        //      when it's done.
        shootAllBalls();

        // 4) Spline to the second spot (the other side), past the center structure.
        driveAlong("Driving to the second spot", toSecondSpot);

        // 5) Empty the flower: flippers down, back up a little, slam forward, run the intake.
        emptyFlower();

        // 6) Is the other side's row up? (2 seconds at most)
        getSecondSide();

        // 7-9) If it's up: face that CELL, aim, wait until locked on and up to speed, then shoot.
        //      The turret aims at, and measures the distance to, that CELL's tags only.
        if (secondSide == Side.UP) {
            aim.lookOnlyFor(SECOND_UP_FIRST_TAG, SECOND_UP_LAST_TAG);
            if (TURN_TO_FACE_CELL_FOR_SECOND_SHOT) faceSecondCell();
            shootAllBalls();
            aim.lookForAnyTag();
        }

        // 10) Spline to the last spot.
        driveAlong("Driving to the third spot", toThirdSpot);

        // Done. The turret keeps aiming until the end of the auto, like in the TeleOp.
        step = "Done";
        while (opModeIsActive()) {
            aimUpdate();
            showStatus();
        }
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
        setIntakePower(0.0);
        aim.stop();
        PoseStorage.save(drive.localizer.getPose(), IS_RED);
    }

    /**
     * Shoots everything that's loaded, like pressing LT and then holding RT once the light is green:
     *   1. Starts the spin motor (its speed comes from the tag distance, like in the TeleOp) and waits,
     *      with the turret aiming, until the turret is locked on AND the spin motor is up to speed.
     *      After MAX_AIM_WAIT_SEC (4 s) it stops waiting and shoots anyway (sooner, and with a shorter
     *      feed, if it would otherwise leave for the third spot after LEAVE_FOR_THIRD_SPOT_BY_SEC).
     *   2. Runs the intake for FEED_TIME_SEC (3 s) to feed the balls into the shooter.
     *   3. Turns the intake and the spin motor off.
     * The robot stays still the whole time.
     */
    private void shootAllBalls() {
        if (!opModeIsActive()) return;

        // 1) Aim and spin up
        step = "shootAllBalls(): waiting for locked on + up to speed";
        aim.spinOn();
        ElapsedTime timer = new ElapsedTime();
        aimUpdate();   // sets the spin motor's target speed before the first check
        while (opModeIsActive() && !(aim.isLocked() && aim.spinAtSpeed())
                && timer.seconds() < MAX_AIM_WAIT_SEC && secondsBeforeLeaving() > FEED_TIME_SEC) {
            aimUpdate();
            showStatus();
        }

        // 2) Shoot
        if (aim.isLocked() && aim.spinAtSpeed()) {
            step = String.format(Locale.US, "shootAllBalls(): shooting (locked on + up to speed after %.1f s)",
                    timer.seconds());
        } else {
            String notReady = !aim.isLocked() && !aim.spinAtSpeed() ? "NOT locked on, NOT up to speed"
                    : !aim.isLocked() ? "NOT locked on" : "NOT up to speed";
            step = String.format(Locale.US, "shootAllBalls(): shooting after %.1f s, %s", timer.seconds(), notReady);
        }
        setIntakePower(INTAKE_POWER);
        timer.reset();
        while (opModeIsActive() && timer.seconds() < FEED_TIME_SEC && secondsBeforeLeaving() > 0.0) {
            aimUpdate();
            showStatus();
        }

        // 3) Stop
        setIntakePower(0.0);
        aim.spinOff();
    }

    /**
     * At the second spot, facing the flower on the +x wall:
     *   1. Flips both flippers DOWN.
     *   2. Backs up a little: BACK_UP_IN (3 in), measured with the Pinpoint, BACK_UP_MAX_SEC at most.
     *   3. Stops and waits until the flippers are all the way down: FLIPPER_DOWN_SEC after step 1.
     *   4. Drives forward into the flower at SLAM_POWER for SLAM_TIME_SEC.
     *   5. Runs the intake for INTAKE_TIME_SEC (5 s).
     *   6. Leaves the flippers DOWN (they don't go back up in the auto).
     * The turret keeps aiming the whole time.
     */
    private void emptyFlower() {
        if (!opModeIsActive()) return;

        // 1) Flippers down
        step = "emptyFlower(): flippers down, backing up";
        flippers.setFlip(Flip.DOWN);
        ElapsedTime sinceFlippersDown = new ElapsedTime();

        // 2) Back up a little (Road Runner's back, away from the flower)
        Vector2d from = drive.localizer.getPose().position;
        ElapsedTime timer = new ElapsedTime();
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(-BACK_UP_POWER, 0.0), 0.0));
        while (opModeIsActive() && timer.seconds() < BACK_UP_MAX_SEC
                && drive.localizer.getPose().position.minus(from).norm() < BACK_UP_IN) {
            aimUpdate();   // also reads the Pinpoint
            showStatus();
        }
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));

        // 3) Wait, standing still, until the flippers are all the way down
        step = "emptyFlower(): waiting for the flippers to be all the way down";
        while (opModeIsActive() && sinceFlippersDown.seconds() < FLIPPER_DOWN_SEC) {
            aimUpdate();
            showStatus();
        }

        // 4) Slam forward into the flower
        if (!opModeIsActive()) return;
        step = "emptyFlower(): slamming forward";
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(SLAM_POWER, 0.0), 0.0));
        timer.reset();
        while (opModeIsActive() && timer.seconds() < SLAM_TIME_SEC) {
            aimUpdate();
            showStatus();
        }
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));

        // 5) Run the intake
        runIntake(INTAKE_TIME_SEC);

        // 6) The flippers STAY DOWN after the flower is emptied (they used to go back up here). They go
        //    UP again at the next INIT (this auto's or the TeleOp's).
    }

    /**
     * Before the second shot. The shooter is fixed to the robot (only the camera is on the turret), and
     * squared up to the flower it points about 13 degrees beside the CELL. So it backs away from the
     * flower TURN_CLEARANCE_IN (BACK_UP_MAX_SEC at most), so its corners clear the flower, then turns in
     * place until the shooter (Road Runner's BACK, the TeleOp FRONT) faces SECOND_CELL. The turret turns
     * back by however much the robot turns, so it stays on the tags.
     */
    private void faceSecondCell() {
        if (!opModeIsActive()) return;
        step = "Backing away from the flower, to turn";
        Vector2d from = drive.localizer.getPose().position;
        ElapsedTime timer = new ElapsedTime();
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(-BACK_UP_POWER, 0.0), 0.0));
        while (opModeIsActive() && timer.seconds() < BACK_UP_MAX_SEC
                && drive.localizer.getPose().position.minus(from).norm() < TURN_CLEARANCE_IN) {
            aimUpdate();   // also reads the Pinpoint
            showStatus();
        }
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
        if (!opModeIsActive()) return;

        // The heading that points Road Runner's BACK (the shooter) at the CELL
        Pose2d pose = drive.localizer.getPose();
        double heading = Math.atan2(SECOND_CELL.y - pose.position.y, SECOND_CELL.x - pose.position.x) + Math.PI;
        driveAlong("Turning so the shooter faces the CELL", drive.actionBuilder(pose).turnTo(heading).build());
    }

    /** Seconds until the robot must leave for the third spot (LEAVE_FOR_THIRD_SPOT_BY_SEC after START). */
    private double secondsBeforeLeaving() {
        return LEAVE_FOR_THIRD_SPOT_BY_SEC - autoTimer.seconds();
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

    /**
     * Follows a path built with drive.actionBuilder, with the turret aiming the whole way. Stops the wheels
     * and returns if the auto is stopped (or AUTO ends) partway.
     */
    private void driveAlong(String what, Action path) {
        if (!opModeIsActive()) return;
        step = what;
        Actions.runBlocking(new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                if (!opModeIsActive()) {
                    drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
                    return false;
                }
                boolean running = path.run(packet);   // reads the Pinpoint and drives
                aimFromLastPose();                    // so the Pinpoint is read once per loop, not twice
                showStatus();
                return running;
            }

            @Override
            public void preview(@NonNull Canvas fieldOverlay) {
                path.preview(fieldOverlay);
            }
        });
    }

    /**
     * Looks with the Limelight for up to LOOK_TIME_SEC (2 s). If it sees any tag from 38 to 41,
     * secondSide = UP. Otherwise, secondSide = DOWN.
     */
    private Side getSecondSide() {
        secondSide = seesTag("getSecondSide()", SECOND_UP_FIRST_TAG, SECOND_UP_LAST_TAG) ? Side.UP : Side.DOWN;
        return secondSide;
    }

    /**
     * Watches the Limelight for up to LOOK_TIME_SEC, with the turret aiming. Returns true as soon as the
     * camera sees a tag with an id from firstTag to lastTag (any tag in view, not only the one the turret
     * aims at), or false if it doesn't see one in time.
     */
    private boolean seesTag(String name, int firstTag, int lastTag) {
        step = name + ": looking for tags " + firstTag + "-" + lastTag;
        // The turret searches for this row only. Otherwise, locked on the other row, it would never turn
        // to look for this one.
        aim.lookOnlyFor(firstTag, lastTag);
        ElapsedTime timer = new ElapsedTime();
        boolean seen = false;
        while (opModeIsActive() && timer.seconds() < LOOK_TIME_SEC && !seen) {
            aimUpdate();
            for (int id : aim.tagIdsInView()) {
                if (id >= firstTag && id <= lastTag) seen = true;
            }
            showStatus();
        }
        aim.lookForAnyTag();
        return seen;
    }

    /**
     * The turret and spin motor, like the TeleOp, on every loop. Reads the Pinpoint first, so the turret
     * can turn back by however much the robot turned (see TagLockAndAutoRpm.update(heading)).
     */
    private void aimUpdate() {
        drive.updatePoseEstimate();
        aimFromLastPose();
    }

    /** aimUpdate() without reading the Pinpoint: for loops where the path follower just read it. */
    private void aimFromLastPose() {
        aim.update(drive.localizer.getPose().heading.toDouble());
        PoseStorage.save(drive.localizer.getPose(), IS_RED);   // for the TeleOp, every loop
    }

    /** Both intake motors always get the same power. */
    private void setIntakePower(double power) {
        intakeLeft.setPower(power);
        intakeRight.setPower(power);
    }

    /**
     * During Init: where the Pinpoint says the robot is, and a warning if it moved or turned since INIT.
     * The Pinpoint zeroes at INIT, so Road Runner thinks the robot is exactly at START_POSE then. If the
     * robot is moved or turned afterwards, the whole path is followed from the wrong spot, or turned.
     */
    private void addInitPoseCheck() {
        // A pod that isn't plugged in (or a bad cable) stops the Pinpoint: Road Runner then thinks the
        // robot never moves and drives it way off the path. CALIBRATING is normal for a moment after INIT.
        GoBildaPinpointDriver.DeviceStatus status = pinpointStatus();
        if (status != GoBildaPinpointDriver.DeviceStatus.READY
                && status != GoBildaPinpointDriver.DeviceStatus.CALIBRATING) {
            telemetry.addLine("!! Pinpoint status " + status + " (should be READY).");
            telemetry.addLine("!! Check both odometry pod cables. Don't START like this.");
        }

        Pose2d pose = drive.localizer.getPose();
        double movedIn = Math.hypot(pose.position.x - START_POSE.position.x, pose.position.y - START_POSE.position.y);
        double turnedDeg = Math.toDegrees(pose.heading.minus(START_POSE.heading));
        telemetry.addData("Pinpoint", "x %.1f  y %.1f  heading %.1f (should be -62.3, 11.6, 180.0)",
                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
        if (movedIn > MAX_INIT_MOVE_IN || Math.abs(turnedDeg) > MAX_INIT_TURN_DEG) {
            telemetry.addLine(String.format(Locale.US, "!! Moved %.1f in / turned %.1f deg since INIT.", movedIn, turnedDeg));
            telemetry.addLine("!! Press STOP, put the robot on the start spot,");
            telemetry.addLine("!! keep it still and press INIT again. Don't START like this.");
        } else {
            telemetry.addLine("Pinpoint: OK, the robot hasn't moved since INIT.");
        }
    }

    /** What the Pinpoint reported on its last update: READY when it's tracking the robot. */
    private GoBildaPinpointDriver.DeviceStatus pinpointStatus() {
        return ((PinpointLocalizer) drive.localizer).driver.getDeviceStatus();
    }

    /** The Driver Hub: what the auto is doing, what it found, and what the turret and spin motor are doing. */
    private void showStatus() {
        telemetry.addData("Step", step);
        if (pinpointStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            telemetry.addData("!! Pinpoint", pinpointStatus() + " (not tracking: check the pod cables)");
        }
        telemetry.addData("Second side", secondSide == null ? "not looked yet" : secondSide);
        telemetry.addData("Flippers", flippers.getFlip());
        telemetry.addData("Limelight sees tags", tagsText(aim.tagIdsInView()));
        aim.addTelemetry(telemetry);
        Pose2d pose = drive.localizer.getPose();
        telemetry.addData("Robot (Road Runner)", "x %.1f  y %.1f  heading %.1f", pose.position.x, pose.position.y,
                Math.toDegrees(pose.heading.toDouble()));
        telemetry.update();
    }

    private static String tagsText(List<Integer> tags) {
        return tags.isEmpty() ? "none" : tags.toString();
    }
}
