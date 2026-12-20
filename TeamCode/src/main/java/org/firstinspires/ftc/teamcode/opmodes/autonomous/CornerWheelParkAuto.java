package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.opmodes.Flippers;
import org.firstinspires.ftc.teamcode.opmodes.Flippers.Flip;
import org.firstinspires.ftc.teamcode.opmodes.PoseStorage;

import java.util.Locale;

/**
 * The shared code for redAllianceCornerWheelPark and blueAllianceCornerWheelPark. Not an auto by itself
 * (no @Autonomous): those two programs are this code with the alliance picked.
 *
 * PARK ONLY. The robot starts against our alliance wall, just to the RIGHT of our LOADING ZONE (the
 * parking zone), as seen from our driver station. It slides 6" left, so ONE wheel ends up in the zone's
 * corner (where the zone's tape meets the wall), and stays there. No shooting, no intake, no Limelight.
 *
 * WHAT IT DOES (red numbers; blue is the same turned 180 degrees around the field center)
 *   At INIT both flippers go UP (like the other autos).
 *   1. Waits START_DELAY_SEC (0 s), so a partner can go first. Raise it if you'd get in their way.
 *   2. Drives straight toward the zone, from START to CORNER, without turning. It also comes 1" off
 *      the wall on the way, so its side doesn't rub along the wall. Under a second of driving.
 *
 *   Start    (-15, -63)   heading 0   back end (TeleOp FRONT) at the zone's right tape edge, side on the wall
 *   Corner   (-21, -62)   heading 0   one wheel in the zone's corner, 1" off the wall
 *
 * THE PARKING ZONE: PARK = 5 points in AUTO (game manual 10.5.4): the robot must be at least partly
 * inside its own alliance's LOADING ZONE. The red LOADING ZONE is the red-taped box against the -y wall
 * (the red ALLIANCE AREA's wall): x from about -48 to -24, y from -72 to about -61. Its right corner on
 * the wall (from the red drivers' view) is at (-24, -72).
 * At START an 18" robot covers x -24 to -6, y -72 to -54: right next to the zone, none of it inside.
 * At CORNER it covers x -30 to -12, y -71 to -53: a 6 by 10 in piece of it is inside the zone, the
 * corner with the wheel nearest the wall. That wheel is about 3 in inside the tape and 4 in off the
 * wall. The other wheel on that end is at about y -56, past the zone's top tape (-61), so only one
 * wheel is in, and the partner has the rest of the zone.
 *
 * Hardware: the drive and the Pinpoint (Road Runner), and the flippers "flipperLeft" / "flipperRight"
 * (optional). The Limelight, turret, spin motor and intake are not used.
 *
 * FIELD COORDINATES: inches from the center of the field, the same as the MeepMeep window: +x is to the
 * right, +y is up, heading 0 faces +x and positive angles turn counter-clockwise. The field runs from -72
 * to +72.
 *
 * PLACING THE ROBOT (stand at your driver station and look at the field):
 *   - Put it on YOUR alliance's wall (the one in front of you), just to the RIGHT of your LOADING ZONE.
 *   - One side flat against that wall.
 *   - Its TeleOp FRONT end (the end that is NOT the motorFront end) pointing LEFT, at the zone, and just
 *     touching the outside of the zone's tape, not over it.
 *   Red: center at (-15, -63), facing +x (motorFront end to the right). Blue: center at (15, 63),
 *   facing -x (motorFront end to the right, from the blue drivers' view).
 *   Put it down BEFORE you press INIT and keep it still: the Pinpoint zeroes at INIT. During Init, the
 *   Driver Hub warns you if it moved or turned.
 *
 * The move is the same 6" whatever the exact spot, so if the robot starts an inch off, it still ends
 * with one wheel in the corner. To put more (or less) of the robot in the zone, change CORNER_X.
 */
public abstract class CornerWheelParkAuto extends LinearOpMode {

    /** true in redAllianceCornerWheelPark, false in blueAllianceCornerWheelPark. */
    protected abstract boolean isRed();

    // Where things are, in RED field coordinates (blue: turned 180 degrees, see field()).
    // START: the robot's back end (TeleOp FRONT, the -x end) at the zone's right tape edge (x = -24), its
    // side against the -y wall. An 18" robot: center 9" from each.
    private static final double START_X = -15.0, START_Y = -63.0, HEADING_DEG = 0.0;
    // CORNER: 6" toward the zone and 1" off the wall. Each inch toward -x puts more of the robot in the
    // zone; past about -27 the second wheel's end is in too, and the partner has less room.
    private static final double CORNER_X = -21.0, CORNER_Y = -62.0;

    // Seconds to wait after START before driving, so a partner can go first. 0 = go right away.
    private static final double START_DELAY_SEC = 0.0;
    // The move takes under a second. If it's blocked (say, by the partner), it gives up after this long
    // and stops where it is, so it never keeps pushing.
    private static final double MOVE_MAX_SEC = 3.0;

    // During Init, the Driver Hub warns if the robot moved more than this (inches / degrees) since INIT.
    private static final double MAX_INIT_MOVE_IN = 1.0;
    private static final double MAX_INIT_TURN_DEG = 2.0;

    private boolean red;
    private Pose2d startPose;
    private Pose2d cornerPose;
    private MecanumDrive drive;
    private String step = "";

    @Override
    public void runOpMode() {
        red = isRed();
        startPose = field(START_X, START_Y, HEADING_DEG);
        cornerPose = field(CORNER_X, CORNER_Y, HEADING_DEG);
        String name = red ? "redAllianceCornerWheelPark" : "blueAllianceCornerWheelPark";
        String color = red ? "red" : "blue";

        drive = new MecanumDrive(hardwareMap, startPose);

        // The flippers go UP here. If they aren't in the Robot Configuration, the auto still runs.
        Flippers flippers = new Flippers(hardwareMap);
        flippers.setFlip(Flip.UP);

        // Build the path BEFORE start, so the robot moves the instant it's told to.
        // A straight line to CORNER at a constant heading: the robot doesn't turn.
        Action toCorner = drive.actionBuilder(startPose)
                .strafeTo(cornerPose.position)
                .build();

        // Until START: check that the robot hasn't moved since INIT. Nothing moves until START.
        while (opModeInInit()) {
            drive.updatePoseEstimate();
            telemetry.addLine(name + " (PARK ONLY, one wheel in the zone's corner).");
            telemetry.addLine("On your wall, just RIGHT of your LOADING ZONE (from your driver station),");
            telemetry.addLine("TeleOp FRONT pointing at the zone, touching the outside of its tape?");
            telemetry.addData("Start", "x %.1f  y %.1f  heading %.0f", startPose.position.x, startPose.position.y,
                    Math.toDegrees(startPose.heading.toDouble()));
            telemetry.addData("Start delay", "%.1f s, then 6\" into the %s LOADING ZONE's corner",
                    START_DELAY_SEC, color);
            addInitPoseCheck();
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;

        // 1) Wait for the partner, if START_DELAY_SEC > 0
        step = String.format(Locale.US, "Waiting %.1f s (START_DELAY_SEC)", START_DELAY_SEC);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < START_DELAY_SEC) {
            update();
            sleep(20);
        }

        // 2) One wheel into the corner of the LOADING ZONE
        follow("Moving a wheel into the " + color + " LOADING ZONE's corner", toCorner, MOVE_MAX_SEC);

        // Done: stay still until the end of AUTO.
        step = "Parked: one wheel in the corner";
        while (opModeIsActive()) {
            update();
            sleep(20);
        }
        PoseStorage.save(drive.localizer.getPose(), red);
    }

    /** Runs a Road Runner action for maxSec at most (or until the auto is stopped), then stops the wheels. */
    private void follow(String what, Action action, double maxSec) {
        step = what;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < maxSec) {
            if (!action.run(new TelemetryPacket())) break;   // reads the Pinpoint and drives
            PoseStorage.save(drive.localizer.getPose(), red);
            showStatus();
        }
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
    }

    /** One loop while not driving: reads the Pinpoint, saves the pose for the TeleOp, shows the status. */
    private void update() {
        drive.updatePoseEstimate();
        PoseStorage.save(drive.localizer.getPose(), red);
        showStatus();
    }

    /** A red field pose; for blue, the same turned 180 degrees around the field center. */
    private Pose2d field(double x, double y, double headingDeg) {
        return red ? new Pose2d(x, y, Math.toRadians(headingDeg))
                : new Pose2d(-x, -y, Math.toRadians(headingDeg + 180));
    }

    /** During Init: where the Pinpoint says the robot is, and a warning if it moved or turned since INIT. */
    private void addInitPoseCheck() {
        GoBildaPinpointDriver.DeviceStatus status = pinpointStatus();
        if (status != GoBildaPinpointDriver.DeviceStatus.READY
                && status != GoBildaPinpointDriver.DeviceStatus.CALIBRATING) {
            telemetry.addLine("!! Pinpoint status " + status + " (should be READY).");
            telemetry.addLine("!! Check both odometry pod cables. Don't START like this.");
        }

        Pose2d pose = drive.localizer.getPose();
        double movedIn = Math.hypot(pose.position.x - startPose.position.x, pose.position.y - startPose.position.y);
        double turnedDeg = Math.toDegrees(pose.heading.minus(startPose.heading));
        telemetry.addData("Pinpoint", "x %.1f  y %.1f  heading %.1f", pose.position.x, pose.position.y,
                Math.toDegrees(pose.heading.toDouble()));
        if (movedIn > MAX_INIT_MOVE_IN || Math.abs(turnedDeg) > MAX_INIT_TURN_DEG) {
            telemetry.addLine(String.format(Locale.US, "!! Moved %.1f in / turned %.1f deg since INIT.", movedIn, turnedDeg));
            telemetry.addLine("!! Press STOP, put the robot on the start spot,");
            telemetry.addLine("!! keep it still and press INIT again. Don't START like this.");
        } else {
            telemetry.addLine("Pinpoint: OK, the robot hasn't moved since INIT.");
        }
    }

    private GoBildaPinpointDriver.DeviceStatus pinpointStatus() {
        return ((PinpointLocalizer) drive.localizer).driver.getDeviceStatus();
    }

    private void showStatus() {
        telemetry.addData("Step", step);
        if (pinpointStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            telemetry.addData("!! Pinpoint", pinpointStatus() + " (not tracking: check the pod cables)");
        }
        Pose2d pose = drive.localizer.getPose();
        telemetry.addData("Robot (Road Runner)", "x %.1f  y %.1f  heading %.1f", pose.position.x, pose.position.y,
                Math.toDegrees(pose.heading.toDouble()));
        telemetry.addData("Corner target", "x %.1f  y %.1f", cornerPose.position.x, cornerPose.position.y);
        telemetry.update();
    }
}
