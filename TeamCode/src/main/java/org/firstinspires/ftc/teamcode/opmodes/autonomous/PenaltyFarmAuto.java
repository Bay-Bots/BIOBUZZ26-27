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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.opmodes.Flippers;
import org.firstinspires.ftc.teamcode.opmodes.Flippers.Flip;
import org.firstinspires.ftc.teamcode.opmodes.PoseStorage;
import org.firstinspires.ftc.teamcode.opmodes.RgbIndicatorLight;
import org.firstinspires.ftc.teamcode.opmodes.ShooterRpmTable;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.PenaltyFarmPlanner.Move;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.PenaltyFarmPlanner.Pose;

import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * The shared code for redAlliancePenaltyFarm and blueAlliancePenaltyFarm. Not an auto by itself (no
 * @Autonomous): those two programs are this code with the alliance picked.
 *
 * WHAT IT DOES
 *   1. Waits START_DELAY_SEC (0 s), so a partner can go first.
 *   2. Drives random straight moves around the field: each one goes a random 12-48" in a random direction,
 *      turns a random amount (up to 90 degrees either way) on the way, at a random top speed. Every move is
 *      checked first so the robot keeps clear of the walls, the HIVE, the FLOWERS, the wall racks and the
 *      other alliance's LOADING ZONE (see PenaltyFarmPlanner for the map and the clearances). Each move
 *      starts from where the Pinpoint says the robot really is, so it carries on correctly after a push.
 *   3. PARKS: before each move it checks there is still time to do the move AND drive to PARK by
 *      PARK_DONE_BY_SEC (29 s). When there isn't, it drives to PARK around the HIVE, the same way as
 *      the park autos: one corner (one wheel) in our LOADING ZONE, so the partner has room.
 *      Red PARK (-21, -57) heading 0, blue PARK (21, 57) heading 180.
 *   From START until it is parked: the spin motor runs at SPIN_RPM (6000, full speed) and the intake
 *   runs, so it shoots whatever it picks up, and the RGB light flashes through every color
 *   (LIGHT_STEP_SEC each). All three stop once it is parked. Each is skipped if it isn't in the Robot
 *   Configuration ("spinMotor", "intakeLeft" + "intakeRight", "rgbLight"). No Limelight.
 *   The flippers go UP at INIT, like the other autos.
 *
 * PLACING THE ROBOT: exactly like the other autos of the same color. Red: center at (62.3, -11.6), facing
 * +x, motorFront end (the BACK in TeleOp) against the +x wall. Blue: center at (-62.3, 11.6), facing -x,
 * motorFront end against the -x wall. Put it down BEFORE you press INIT and keep it still: the Pinpoint
 * zeroes at INIT. Run it only after Road Runner is tuned (ROADRUNNER_GUIDE.md).
 *
 * It can't see other robots: it only avoids the field's structures.
 */
public abstract class PenaltyFarmAuto extends LinearOpMode {

    /** true in redAlliancePenaltyFarm, false in blueAlliancePenaltyFarm. */
    protected abstract boolean isRed();

    // Seconds to wait after START before driving, so a partner can go first. 0 = go right away.
    private static final double START_DELAY_SEC = 0.0;
    // The robot must be parked by this many seconds after START (AUTO is 30).
    private static final double PARK_DONE_BY_SEC = 29.0;
    // 0 = a different random path every run. Any other number repeats the same path every run (testing).
    private static final long RANDOM_SEED = 0;
    // During Init, the Driver Hub warns if the robot moved more than this since INIT
    private static final double MAX_INIT_MOVE_IN = 1.0;
    private static final double MAX_INIT_TURN_DEG = 2.0;

    // While it roams and parks: the spin motor's speed (6000 = the goBILDA motor's full speed), the
    // intake's power (it feeds everything it picks up into the shooter), and how long each light color shows.
    private static final double SPIN_RPM = 6000.0;
    private static final double SPIN_TICKS_PER_REV = 28.0;
    private static final double INTAKE_POWER = 1.0;
    private static final DcMotorSimple.Direction INTAKE_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction INTAKE_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    private static final double LIGHT_STEP_SEC = 0.15;
    private static final double[] LIGHT_COLORS = {
            RgbIndicatorLight.RED, RgbIndicatorLight.ORANGE, RgbIndicatorLight.YELLOW, RgbIndicatorLight.SAGE,
            RgbIndicatorLight.GREEN, RgbIndicatorLight.AZURE, RgbIndicatorLight.BLUE, RgbIndicatorLight.INDIGO,
            RgbIndicatorLight.VIOLET, RgbIndicatorLight.WHITE};

    private DcMotorEx spinMotor, intakeLeft, intakeRight;   // null if not in the Robot Configuration
    private Servo light;                                    // null if not in the Robot Configuration
    private final ShooterRpmTable.SpinRamp spinRamp = new ShooterRpmTable.SpinRamp();
    private boolean showOn = false;                         // spin + intake + light running
    private int lightIndex = -1;

    private boolean red;
    private Pose2d startPose;
    private MecanumDrive drive;
    private PenaltyFarmPlanner planner;
    private String step = "";
    private int moves = 0;
    private final ElapsedTime autoTimer = new ElapsedTime();   // reset at START: AUTO's 30 s

    @Override
    public void runOpMode() {
        red = isRed();
        // Red numbers; blue is the same turned 180 degrees around the field center
        startPose = red ? new Pose2d(62.3, -11.6, 0.0) : new Pose2d(-62.3, 11.6, Math.PI);
        Pose park = red ? new Pose(-21, -57, 0.0) : new Pose(21, 57, Math.PI);
        planner = new PenaltyFarmPlanner(red, park);
        Random rng = RANDOM_SEED == 0 ? new Random() : new Random(RANDOM_SEED);

        drive = new MecanumDrive(hardwareMap, startPose);
        Flippers flippers = new Flippers(hardwareMap);   // skipped if not in the Robot Configuration
        flippers.setFlip(Flip.UP);
        setUpShow();

        while (opModeInInit()) {
            drive.updatePoseEstimate();
            telemetry.addLine(String.format(Locale.US, "%s. Is the robot at (%.1f, %.1f), facing %s,",
                    red ? "redAlliancePenaltyFarm" : "blueAlliancePenaltyFarm",
                    startPose.position.x, startPose.position.y, red ? "+x" : "-x"));
            telemetry.addLine(String.format(Locale.US, "motorFront end (TeleOp BACK) against the %s wall? Press START.",
                    red ? "+x" : "-x"));
            addInitPoseCheck();
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;
        autoTimer.reset();
        showOn = true;   // spin, intake and light from START until parked

        // 1) Wait for the partner
        step = "Waiting (START_DELAY_SEC)";
        while (opModeIsActive() && autoTimer.seconds() < START_DELAY_SEC) {
            update();
        }

        // 2) Random moves, while there is time for the move AND the drive to PARK after it
        double lastDirection = Double.NaN;
        while (opModeIsActive()) {
            Pose2d begin = update();
            Pose now = pose(begin);
            Move move = planner.randomMove(now, rng, lastDirection);
            double t = autoTimer.seconds();
            if (move != null && t + move.seconds + move.parkSeconds <= PARK_DONE_BY_SEC) {
                step = String.format(Locale.US, "Random move %d to (%.0f, %.0f)", moves + 1, move.end.x, move.end.y);
                driveTo(begin, move.end, move.speed, move.seconds);
                lastDirection = move.direction;
                moves++;
            } else if (move == null && t + planner.parkSeconds(now) < PARK_DONE_BY_SEC - 1.0) {
                step = "No clear move from here, trying again";   // boxed in: wait a moment
                ElapsedTime wait = new ElapsedTime();
                while (opModeIsActive() && wait.seconds() < 0.2) update();
            } else {
                break;   // time to park
            }
        }

        // 3) Park: one leg at a time around the HIVE, re-planned from where the robot really is
        for (int leg = 0; leg < 20 && opModeIsActive(); leg++) {
            Pose2d begin = update();
            Pose now = pose(begin);
            if (planner.atPark(now)) break;
            List<Pose> route = planner.parkRoute(now);
            if (route != null) {
                step = String.format(Locale.US, "Parking: leg %d of %d", leg + 1, route.size());
                Pose next = route.get(0);
                driveTo(begin, next, PenaltyFarmPlanner.MAX_SPEED_IN_PER_SEC,
                        PenaltyFarmPlanner.moveSeconds(Math.hypot(next.x - now.x, next.y - now.y),
                                PenaltyFarmPlanner.wrap(next.h - now.h), PenaltyFarmPlanner.MAX_SPEED_IN_PER_SEC));
            } else {
                // Too close to something to turn or get through: move away first
                Move away = planner.randomMove(now, rng, Double.NaN);
                if (away == null) break;
                step = "Parking: moving clear first";
                driveTo(begin, away.end, away.speed, away.seconds);
            }
        }

        // Done: stay still until the end of AUTO, with the spin motor, intake and light off
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
        showOn = false;
        updateShow();
        step = planner.atPark(pose(drive.localizer.getPose())) ? "Parked" : "Stopped (couldn't reach PARK)";
        while (opModeIsActive()) update();
        PoseStorage.save(drive.localizer.getPose(), red);
    }

    /**
     * Drives a straight line from begin to target, turning to target's heading on the way, at up to
     * `speed` in/s (and within Road Runner's own limits). Gives up after twice the estimated time.
     */
    private void driveTo(Pose2d begin, Pose target, double speed, double estimatedSec) {
        double dist = Math.hypot(target.x - begin.position.x, target.y - begin.position.y);
        double turn = PenaltyFarmPlanner.wrap(target.h - begin.heading.toDouble());
        Action action;
        if (dist >= 0.5) {
            action = drive.actionBuilder(begin)
                    .strafeToLinearHeading(new Vector2d(target.x, target.y), target.h,
                            new MinVelConstraint(Arrays.asList(drive.defaultVelConstraint,
                                    new TranslationalVelConstraint(speed))))
                    .build();
        } else if (Math.abs(turn) >= Math.toRadians(1.0)) {
            action = drive.actionBuilder(begin).turnTo(target.h).build();
        } else {
            return;   // already there
        }
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < 2 * estimatedSec + 1.0) {
            if (!action.run(new TelemetryPacket())) break;   // reads the Pinpoint and drives
            PoseStorage.save(drive.localizer.getPose(), red);
            updateShow();
            showStatus();
        }
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
    }

    /** One loop while not driving: reads the Pinpoint, saves the pose for the TeleOp, shows the status. */
    private Pose2d update() {
        drive.updatePoseEstimate();
        Pose2d p = drive.localizer.getPose();
        PoseStorage.save(p, red);
        updateShow();
        showStatus();
        return p;
    }

    /** Finds and sets up the spin motor, intake and light (each optional), all off. */
    private void setUpShow() {
        spinMotor = hardwareMap.tryGet(DcMotorEx.class, "spinMotor");
        if (spinMotor != null) {
            spinMotor.setDirection(DcMotorSimple.Direction.FORWARD);   // the same as the shooting autos
            spinMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            ShooterRpmTable.applySpinPidf(spinMotor);
            spinMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            spinMotor.setPower(0.0);
        }
        intakeLeft = hardwareMap.tryGet(DcMotorEx.class, "intakeLeft");
        intakeRight = hardwareMap.tryGet(DcMotorEx.class, "intakeRight");
        for (DcMotorEx m : new DcMotorEx[]{intakeLeft, intakeRight}) {
            if (m == null) continue;
            m.setDirection(m == intakeLeft ? INTAKE_LEFT_DIRECTION : INTAKE_RIGHT_DIRECTION);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0.0);
        }
        light = hardwareMap.tryGet(Servo.class, "rgbLight");
        if (light != null) light.setPosition(RgbIndicatorLight.OFF);
    }

    /** Every loop: spin motor at SPIN_RPM, intake on, light stepping through the colors; or all off. */
    private void updateShow() {
        if (showOn) {
            if (spinMotor != null) {
                double actualRpm = spinMotor.getVelocity() * 60.0 / SPIN_TICKS_PER_REV;
                spinMotor.setVelocity(spinRamp.next(SPIN_RPM, actualRpm) * SPIN_TICKS_PER_REV / 60.0);
            }
            if (intakeLeft != null) intakeLeft.setPower(INTAKE_POWER);
            if (intakeRight != null) intakeRight.setPower(INTAKE_POWER);
            int index = (int) (autoTimer.seconds() / LIGHT_STEP_SEC) % LIGHT_COLORS.length;
            if (light != null && index != lightIndex) light.setPosition(LIGHT_COLORS[index]);
            lightIndex = index;
        } else if (lightIndex != -1) {   // just turned off: once
            // Output off so the flywheel coasts down (setPower(0) here would ask for 0 RPM and brake it hard)
            if (spinMotor != null) spinMotor.setMotorDisable();
            spinRamp.stop();
            if (intakeLeft != null) intakeLeft.setPower(0.0);
            if (intakeRight != null) intakeRight.setPower(0.0);
            if (light != null) light.setPosition(RgbIndicatorLight.OFF);
            lightIndex = -1;
        }
    }

    private static Pose pose(Pose2d p) {
        return new Pose(p.position.x, p.position.y, p.heading.toDouble());
    }

    /** During Init: a warning if the Pinpoint isn't tracking, or the robot moved or turned since INIT. */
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
        telemetry.addData("Time", "%.1f s (parked by %.0f s)", autoTimer.seconds(), PARK_DONE_BY_SEC);
        if (pinpointStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            telemetry.addData("!! Pinpoint", pinpointStatus() + " (not tracking: check the pod cables)");
        }
        Pose2d pose = drive.localizer.getPose();
        telemetry.addData("Robot (Road Runner)", "x %.1f  y %.1f  heading %.1f", pose.position.x, pose.position.y,
                Math.toDegrees(pose.heading.toDouble()));
        telemetry.addData("Park target", "x %.1f  y %.1f", planner.park().x, planner.park().y);
        telemetry.update();
    }
}
