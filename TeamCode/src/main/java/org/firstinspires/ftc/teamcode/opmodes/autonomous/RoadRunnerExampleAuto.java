package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;

/**
 * Example Road Runner autonomous: a template for our real autos.
 *
 * Run this only AFTER Road Runner is tuned (see ROADRUNNER_GUIDE.md). With untuned numbers the robot
 * will not follow the path.
 *
 * It only uses what OB TeleOp Consolidated uses, with the same names and settings:
 *   - the drive motors and the Pinpoint (Road Runner)
 *   - the intake "intakeLeft" + "intakeRight": RT runs it and RB runs it backwards in the TeleOp
 *   - through TagLockAndAutoRpm (a copy of the TeleOp's PART A and PART B): the Limelight "limelight",
 *     the turret servo "camServo", the spin motor "spinMotor" and the RGB light "rgbLight"
 *
 * THE TURRET AIMS THE WHOLE TIME, like the TeleOp: from START to the end of the auto, on every loop
 * (while driving, launching, picking up and after the path), it searches for the tags, aligns and stays
 * locked on. The spin motor takes its speed from the tag distance, like the TeleOp. Like the TeleOp, the
 * turret goes to 0.32 at INIT and starts moving at START.
 *
 * Launching works like the TeleOp: start the spin motor (LT), wait until it's up to speed and the turret
 * is locked on (green light), then run the intake (hold RT) to feed the game pieces into it.
 *
 * What it does (start-relative, so it needs about 5 ft of open floor in front of the robot and 4 ft to
 * its left): drive 24" forward while the spin motor speeds up, launch, stop the spin motor and slide over
 * to a pickup spot with the intake on, drive back while the spin motor speeds up again, launch again,
 * then park with a curve. It launches anything that is loaded, so test it empty or aimed somewhere safe.
 *
 * "Forward" (+x) is Road Runner's front: the end with motorFrontLeft and motorFrontRight. That is the
 * BACK when you drive the TeleOp.
 *
 * The path is the SAME code as MeepMeepTesting.java, so you can preview it on a laptop first.
 *
 * How a Road Runner auto works:
 *   - An "Action" is anything the robot does over time: following a path, spinning up a motor, waiting.
 *   - drive.actionBuilder(START_POSE) chains paths and mechanism Actions into one big Action.
 *   - Actions.runBlocking(...) runs it until it is done (or STOP is pressed).
 *
 * To test driving only, delete the spin and intake lines from the path.
 */
@Autonomous(name = "RR Example Auto", group = "Road Runner")
public class RoadRunnerExampleAuto extends LinearOpMode {

    // Where the robot starts. Keep this the same as START_POSE in MeepMeepTesting and coordinatePointsGet.
    // (0, 0, 0) = "wherever the robot is, facing forward". See the guide for field coordinates.
    public static final Pose2d START_POSE = new Pose2d(0, 0, Math.toRadians(0));

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap, START_POSE);
        // The turret tag lock and the spin motor, the same as the TeleOp. The turret goes to 0.32 here.
        TagLockAndAutoRpm aim = new TagLockAndAutoRpm(hardwareMap);
        SpinMotor spin = new SpinMotor(aim);
        Intake intake = new Intake(hardwareMap);

        // Build the path BEFORE start. Building takes a moment, so doing it now means the robot moves the
        // instant START is pressed.
        // ============================== PATH START ==============================
        Action path = drive.actionBuilder(START_POSE)
                // 1) Start the spin motor (LT in the TeleOp) and, at the same time, drive forward 24" to the
                //    launch spot. afterTime(0, X) = "start X now and keep going" (X runs while driving).
                //    Its speed comes from the tag distance, like the TeleOp.
                .afterTime(0, spin.start())
                .lineToX(24)
                // 2) Launch: wait until the spin motor is up to speed and the turret is locked on, then run
                //    the intake to feed it
                //    (holding RT). stopAndAdd(X) = "stop driving, do X, wait for it to finish".
                .stopAndAdd(spin.waitUntilAtSpeed())
                .stopAndAdd(intake.feed())
                // 3) Stop the spin motor (LB) so the intake doesn't launch what it picks up. Slide to the
                //    pickup spot, turning on the way to 90 degrees: Road Runner's front faces +y. If the
                //    intake is on the other end, use -90 so the intake goes first.
                .stopAndAdd(spin.stop())
                .strafeToLinearHeading(new Vector2d(30, 18), Math.toRadians(90))
                // 4) Intake on (RT), creep 18" through the pickup at 10 in/s, then intake off.
                .afterTime(0, intake.on())
                .strafeTo(new Vector2d(30, 36), new TranslationalVelConstraint(10))
                .stopAndAdd(intake.off())
                // 5) Start the spin motor again and drive back to the launch spot, turning to face forward.
                //    Launch, then stop the spin motor.
                .afterTime(0, spin.start())
                .strafeToLinearHeading(new Vector2d(24, 0), Math.toRadians(0))
                .stopAndAdd(spin.waitUntilAtSpeed())
                .stopAndAdd(intake.feed())
                .stopAndAdd(spin.stop())
                // 6) Park with a smooth curve.
                //    setTangent(angle) = the direction the robot starts MOVING (0 = toward +x).
                //    splineTo(point, angle) = drive to the point, arriving while moving in that direction.
                .setTangent(Math.toRadians(0))
                .splineTo(new Vector2d(48, 24), Math.toRadians(90))
                .build();
        // =============================== PATH END ===============================

        // The Limelight takes a while to boot, so keep asking until it switches pipelines (like the TeleOp)
        while (opModeInInit() && !aim.limelightReady()) {
            telemetry.addLine("Waiting for the Limelight to respond");
            telemetry.update();
            sleep(500);
        }
        aim.startLimelight();

        // Until START: show what the camera sees. Nothing moves until START.
        while (opModeInInit()) {
            aim.readCameraOnly();
            telemetry.addLine("Ready. Is the robot at the start spot, facing forward? Press START.");
            telemetry.addData("Limelight sees tags", aim.tagIdsInView().isEmpty() ? "none" : aim.tagIdsInView());
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) {
            aim.stop();
            return;
        }

        // Runs the whole path. the turret updates on every loop too, so the turret aims the whole way.
        Actions.runBlocking(new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                drive.updatePoseEstimate();
                aim.update(drive.localizer.getPose().heading.toDouble());
                showStatus(drive, aim, "Following the path");
                return path.run(packet);
            }

            @Override
            public void preview(@NonNull Canvas fieldOverlay) {
                path.preview(fieldOverlay);
            }
        });

        // After the path, the turret keeps aiming until the end of the auto, like in the TeleOp.
        // The Driver Hub shows where Road Runner thinks the robot ended up: check it with a tape measure.
        while (opModeIsActive()) {
            drive.updatePoseEstimate();
            aim.update(drive.localizer.getPose().heading.toDouble());
            showStatus(drive, aim, "Done");
        }
        intake.setPower(0.0);
        aim.stop();
    }

    /** The Driver Hub: the step, where Road Runner thinks the robot is, and the turret and spin motor. */
    private void showStatus(MecanumDrive drive, TagLockAndAutoRpm aim, String step) {
        Pose2d pose = drive.localizer.getPose();
        telemetry.addData("Step", step);
        telemetry.addData("Robot (Road Runner)", "x %.1f  y %.1f  heading %.1f", pose.position.x, pose.position.y,
                Math.toDegrees(pose.heading.toDouble()));
        aim.addTelemetry(telemetry);
        telemetry.update();
    }

    /**
     * The spin motor ("spinMotor"), as Road Runner Actions. TagLockAndAutoRpm runs it like the TeleOp: its
     * speed comes from the tag distance (2500 RPM until a tag has been measured).
     */
    public static class SpinMotor {
        private static final double MAX_WAIT_SEC = 2.0; // launch anyway after waiting this long

        private final TagLockAndAutoRpm aim;

        public SpinMotor(TagLockAndAutoRpm aim) {
            this.aim = aim;
        }

        /** Starts the motor (like LT) and finishes right away. It keeps spinning while the robot drives. */
        public Action start() {
            return new InstantAction(aim::spinOn);
        }

        /** Stops the motor (like LB). It coasts down. */
        public Action stop() {
            return new InstantAction(aim::spinOff);
        }

        /**
         * Waits until the motor is up to speed AND the turret is locked on (green light), or MAX_WAIT_SEC,
         * whichever comes first.
         */
        public Action waitUntilAtSpeed() {
            return new WaitUntilAtSpeed();
        }

        /**
         * A custom Action. Road Runner calls run() over and over (every few milliseconds) until it returns false.
         *   return true  = "not done yet, call me again"
         *   return false = "done, move on"
         * Never use sleep() or a while loop inside run(): it would freeze everything else, including driving
         * and the turret.
         */
        private class WaitUntilAtSpeed implements Action {
            private ElapsedTime timer = null;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                if (timer == null) {
                    timer = new ElapsedTime(); // first call: start the timeout clock
                }
                boolean ready = aim.spinAtSpeed() && aim.isLocked();
                return !ready && timer.seconds() < MAX_WAIT_SEC;
            }
        }
    }

    /**
     * The intake ("intakeLeft" and "intakeRight", always the same power), as Road Runner Actions.
     * Same settings as OB TeleOp Consolidated.
     */
    public static class Intake {
        private static final double POWER = 1.0;           // INTAKE_POWER in the TeleOp
        private static final double BACKWARDS_POWER = 1.0; // INTAKE_REVERSE_POWER in the TeleOp
        // How long feed() runs the intake: long enough to push every game piece into the spin motor.
        // Time it in the TeleOp: how long RT has to be held until the last one is launched.
        private static final double FEED_TIME_SEC = 1.5;

        private final DcMotorEx left, right;

        public Intake(HardwareMap hardwareMap) {
            left = hardwareMap.get(DcMotorEx.class, "intakeLeft");
            right = hardwareMap.get(DcMotorEx.class, "intakeRight");
            // INTAKE_LEFT_DIRECTION and INTAKE_RIGHT_DIRECTION in the TeleOp. If you flip one there,
            // flip it here too.
            left.setDirection(DcMotorSimple.Direction.FORWARD);
            right.setDirection(DcMotorSimple.Direction.REVERSE);
            // BRAKE so the rollers stop right away.
            left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            left.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            right.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            setPower(0.0);
        }

        void setPower(double power) {
            left.setPower(power);
            right.setPower(power);
        }

        /** Runs the intake, like holding RT. */
        public Action on() {
            return new InstantAction(() -> setPower(POWER));
        }

        /** Runs the intake backwards, like holding RB. Pushes a stuck game piece back out. */
        public Action backwards() {
            return new InstantAction(() -> setPower(-BACKWARDS_POWER));
        }

        /** Stops the intake, like letting go of RT. */
        public Action off() {
            return new InstantAction(() -> setPower(0.0));
        }

        /** Launches: runs the intake for FEED_TIME_SEC to feed the game pieces into the spin motor, then stops it. */
        public Action feed() {
            return new SequentialAction(on(), new SleepAction(FEED_TIME_SEC), off());
        }
    }
}
