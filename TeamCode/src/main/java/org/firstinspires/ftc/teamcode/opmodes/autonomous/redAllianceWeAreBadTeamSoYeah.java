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
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.opmodes.Flippers;
import org.firstinspires.ftc.teamcode.opmodes.Flippers.Flip;
import org.firstinspires.ftc.teamcode.opmodes.PoseStorage;

import java.util.Locale;

/**
 * redAllianceWeAreBadTeamSoYeah: PARK ONLY, for the red alliance. It starts on the same spot as
 * redAllianceAndWeAreBetterTeamSoYeah, drives under the center structure (the HIVE frame) and parks in
 * the red LOADING ZONE. No shooting, no intake, no Limelight. Use it when the shooter or the turret
 * isn't working, or when the partner's auto is the better one.
 *
 * WHAT IT DOES
 *   At INIT both flippers go UP (like the shooting auto).
 *   1. Waits START_DELAY_SEC (0 s), so a partner can go first. Raise it if you'd get in their way.
 *   2. Drives off the +x wall, passes under the HIVE frame at y = -42, and stops in the red LOADING ZONE
 *      with its center at PARK (-21, -57). It never turns: the heading stays 0 the whole way (mecanum can
 *      drive sideways and backwards). About 4 seconds of driving.
 *
 *   Start   (62.3, -11.6)   heading 0   front (motorFront end) against the +x wall, same as the shooting auto
 *   Under   (10, -42)       heading 0   below the HIVE frame (its bottom edge is at y = -25)
 *   Park    (-21, -57)      heading 0   one corner (one wheel) in the red LOADING ZONE
 *
 * PARK = 5 points in AUTO (game manual 10.5.4): the robot must be at least partly inside its own
 * alliance's LOADING ZONE. The red LOADING ZONE is the red-taped box, about 23 in wide and 11 in deep,
 * against the -y wall (the red ALLIANCE AREA's wall) on the -x side: x from about -48 to -24, y from -72
 * to about -61. Parked at (-21, -57), an 18" robot covers x -30 to -12 and y -66 to -48: only its corner
 * nearest the box (about 6 by 5 in, one wheel) is inside, at the box's +x end, so the partner has the
 * rest of the box. That wheel is about 3 in inside the tape both ways.
 *
 * Hardware: the drive and the Pinpoint (Road Runner), and the flippers "flipperLeft" / "flipperRight"
 * (optional). The Limelight, turret, spin motor and intake are not used.
 *
 * FIELD COORDINATES: inches from the center of the field, the same as the MeepMeep window: +x is to the
 * right, +y is up, heading 0 faces +x and positive angles turn counter-clockwise. The field runs from -72
 * to +72.
 *
 * PLACING THE ROBOT: exactly like redAllianceAndWeAreBetterTeamSoYeah. Its center goes at (62.3, -11.6),
 * facing +x: its front (the motorFront end, which is the BACK when you drive in TeleOp) right against the
 * +x wall, 11.6" toward -y from the middle of the field. Put it down BEFORE you press INIT and keep it
 * still: the Pinpoint zeroes at INIT. During Init, the Driver Hub warns you if it moved or turned.
 */
@Autonomous(name = "redAllianceWeAreBadTeamSoYeah", group = "Road Runner", preselectTeleOp = "OB TeleOp Consolidated")
public class redAllianceWeAreBadTeamSoYeah extends LinearOpMode {

    // Where the robot starts: the same as redAllianceAndWeAreBetterTeamSoYeah.
    public static final Pose2d START_POSE = new Pose2d(62.3, -11.6, Math.toRadians(0));

    // Where the robot's center stops: only one corner (one wheel) in the red LOADING ZONE, so the partner
    // has room (see the top of this file). Each inch toward -x or -y puts more of the robot in the box.
    private static final Vector2d PARK = new Vector2d(-21, -57);

    // Seconds to wait after START before driving, so a partner can go first. 0 = go right away.
    // Keep it under about 20: the drive takes about 4 seconds and AUTO is 30.
    private static final double START_DELAY_SEC = 0.0;

    // This program is for the red alliance (handed to the TeleOp through PoseStorage).
    private static final boolean IS_RED = true;

    // During Init, the Driver Hub warns if the robot moved more than this (inches / degrees) since INIT.
    private static final double MAX_INIT_MOVE_IN = 1.0;
    private static final double MAX_INIT_TURN_DEG = 2.0;

    private MecanumDrive drive;
    private Flippers flippers;
    private String step = "";

    @Override
    public void runOpMode() {
        drive = new MecanumDrive(hardwareMap, START_POSE);

        // The flippers go UP here. If they aren't in the Robot Configuration, the auto still runs.
        flippers = new Flippers(hardwareMap);
        flippers.setFlip(Flip.UP);

        // Build the path BEFORE start, so the robot moves the instant it's told to.
        // ============================== PATH START ==============================
        Action toLoadingZone = drive.actionBuilder(START_POSE)
                // 1) Leave the wall moving down and to the left (-135), like the shooting auto.
                .setTangent(Math.toRadians(-135))
                // 2) Pass under the HIVE frame at (10, -42), moving toward -x (180). The frame's bottom edge
                //    is at y = -25, so an 18" robot here stays about 5" below it. Constant heading: the
                //    robot doesn't turn.
                .splineToConstantHeading(new Vector2d(10, -42), Math.toRadians(180))
                // 3) Into the LOADING ZONE, still moving toward -x (along the wall, not into it), and stop.
                .splineToConstantHeading(PARK, Math.toRadians(180))
                .build();
        // =============================== PATH END ===============================

        // Until START: check that the robot hasn't moved since INIT. Nothing moves until START.
        while (opModeInInit()) {
            drive.updatePoseEstimate();
            telemetry.addLine("redAllianceWeAreBadTeamSoYeah (PARK ONLY). Is the robot at (62.3, -11.6),");
            telemetry.addLine("facing +x, with its motorFront end (the BACK in TeleOp) against the +x wall?");
            telemetry.addData("Start delay", "%.1f s, then it parks in the red LOADING ZONE", START_DELAY_SEC);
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

        // 2) Drive into the LOADING ZONE
        driveAlong("Driving to the red LOADING ZONE", toLoadingZone);

        // Done: stay still until the end of AUTO.
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
        step = "Parked";
        while (opModeIsActive()) {
            update();
            sleep(20);
        }
        PoseStorage.save(drive.localizer.getPose(), IS_RED);
    }

    /** Follows a path built with drive.actionBuilder. Stops the drive if the auto is stopped. */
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
                PoseStorage.save(drive.localizer.getPose(), IS_RED);
                showStatus();
                return running;
            }

            @Override
            public void preview(@NonNull Canvas fieldOverlay) {
                path.preview(fieldOverlay);
            }
        });
    }

    /** One loop while not driving: reads the Pinpoint, saves the pose for the TeleOp, shows the status. */
    private void update() {
        drive.updatePoseEstimate();
        PoseStorage.save(drive.localizer.getPose(), IS_RED);
        showStatus();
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
        double movedIn = Math.hypot(pose.position.x - START_POSE.position.x, pose.position.y - START_POSE.position.y);
        double turnedDeg = Math.toDegrees(pose.heading.minus(START_POSE.heading));
        telemetry.addData("Pinpoint", "x %.1f  y %.1f  heading %.1f (should be 62.3, -11.6, 0.0)",
                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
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
        telemetry.addData("Park target", "x %.1f  y %.1f", PARK.x, PARK.y);
        telemetry.update();
    }
}
