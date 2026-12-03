package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import androidx.annotation.NonNull;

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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;

/**
 * Example Road Runner autonomous: a template for our real autos.
 *
 * Run this only AFTER Road Runner is tuned (see ROADRUNNER_GUIDE.md). With untuned numbers the robot
 * will not follow the path.
 *
 * What it does (start-relative, so it needs about 5 ft of open floor in front of the robot and 4 ft to
 * its left): drive 24" forward while the shooter spins up, shoot, slide over to a pickup spot with the
 * intake on, come back and shoot again, then park with a curve.
 *
 * The path is the SAME code as MeepMeepTesting.java, so you can preview it on a laptop first.
 *
 * How a Road Runner auto works:
 *   - An "Action" is anything the robot does over time: following a path, spinning up a shooter, waiting.
 *   - drive.actionBuilder(START_POSE) chains paths and mechanism Actions into one big Action.
 *   - Actions.runBlocking(...) runs it until it is done (or STOP is pressed).
 *
 * Uses the same hardware names as botAutonomous: shooterLeft, shooterRight, tipperServo, intakeMotor.
 * To test driving only, delete the shooter/intake lines from the path.
 */
@Autonomous(name = "RR Example Auto", group = "Road Runner")
public class RoadRunnerExampleAuto extends LinearOpMode {

    // Where the robot starts. Keep this the same as START_POSE in MeepMeepTesting.
    // (0, 0, 0) = "wherever the robot is, facing forward". See the guide for field coordinates.
    public static final Pose2d START_POSE = new Pose2d(0, 0, Math.toRadians(0));

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap, START_POSE);
        Shooter shooter = new Shooter(hardwareMap);
        Intake intake = new Intake(hardwareMap);

        // Build the path BEFORE start. Building takes a moment, so doing it now means the robot moves the
        // instant START is pressed.
        // ============================== PATH START ==============================
        Action path = drive.actionBuilder(START_POSE)
                // 1) Start the shooter and, at the same time, drive forward 24" to the shooting spot.
                //    afterTime(0, X) = "start X now and keep going" (X runs in parallel with the driving).
                .afterTime(0, shooter.spinUp())
                .lineToX(24)
                // 2) Stop and shoot. stopAndAdd(X) = "stop driving, do X, wait for it to finish".
                .stopAndAdd(shooter.shoot())
                // 3) Slide to the pickup spot, turning to face it on the way (90 degrees = facing +y).
                .strafeToLinearHeading(new Vector2d(30, 18), Math.toRadians(90))
                // 4) Intake on, creep 18" forward through the pickup at 10 in/s, then intake off.
                .afterTime(0, intake.on())
                .strafeTo(new Vector2d(30, 36), new TranslationalVelConstraint(10))
                .stopAndAdd(intake.off())
                // 5) Back to the shooting spot, turning to face forward again. Shoot, then stop the flywheels.
                .strafeToLinearHeading(new Vector2d(24, 0), Math.toRadians(0))
                .stopAndAdd(shooter.shoot())
                .stopAndAdd(shooter.stop())
                // 6) Park with a smooth curve.
                //    setTangent(angle) = the direction the robot starts MOVING (0 = toward +x).
                //    splineTo(point, angle) = drive to the point, arriving while moving in that direction.
                .setTangent(Math.toRadians(0))
                .splineTo(new Vector2d(48, 24), Math.toRadians(90))
                .build();
        // =============================== PATH END ===============================

        telemetry.addLine("Ready. Is the robot at the start spot, facing forward? Press START.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // Runs the whole path. While it runs, watch it live on the dashboard: http://192.168.43.1:8080/dash
        Actions.runBlocking(path);

        // Where Road Runner thinks the robot ended up. Check with a tape measure, and compare with MeepMeep.
        Pose2d end = drive.localizer.getPose();
        telemetry.addData("Ended at x (in)", "%.1f", end.position.x);
        telemetry.addData("Ended at y (in)", "%.1f", end.position.y);
        telemetry.addData("Ended at heading (deg)", "%.1f", Math.toDegrees(end.heading.toDouble()));
        telemetry.update();
        while (opModeIsActive()) {
            idle();
        }
    }

    /**
     * The flywheel shooter and tipper servo, as Road Runner Actions.
     * Same settings as botAutonomous. shoot() fires the tipper once; swap in your real shooting sequence.
     */
    public static class Shooter {
        private static final double TARGET_RPM = 1800;
        private static final double AT_SPEED_TOLERANCE_RPM = 150;
        private static final double SPIN_UP_TIMEOUT_SEC = 2.0; // fire anyway after this long
        private static final double TICKS_PER_REV = 28;       // encoder ticks per flywheel motor turn
        private static final double TIPPER_FIRE = 0.25;
        private static final double TIPPER_REST = 0.10;
        private static final double FIRE_TIME_SEC = 0.35;

        private final DcMotorEx left, right;
        private final Servo tipper;

        public Shooter(HardwareMap hardwareMap) {
            left = hardwareMap.get(DcMotorEx.class, "shooterLeft");
            right = hardwareMap.get(DcMotorEx.class, "shooterRight");
            tipper = hardwareMap.get(Servo.class, "tipperServo");

            for (DcMotorEx motor : new DcMotorEx[] {left, right}) {
                motor.setDirection(DcMotorSimple.Direction.FORWARD);
                motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            }
            tipper.setPosition(TIPPER_REST);
        }

        private void setRpm(double rpm) {
            double ticksPerSec = rpm * TICKS_PER_REV / 60.0;
            left.setVelocity(ticksPerSec);   // the left flywheel spins "+" to shoot
            right.setVelocity(-ticksPerSec); // the right flywheel spins "-" to shoot
        }

        private boolean atSpeed() {
            double leftRpm = left.getVelocity() * 60.0 / TICKS_PER_REV;
            double rightRpm = -right.getVelocity() * 60.0 / TICKS_PER_REV;
            return Math.abs(leftRpm - TARGET_RPM) <= AT_SPEED_TOLERANCE_RPM
                    && Math.abs(rightRpm - TARGET_RPM) <= AT_SPEED_TOLERANCE_RPM;
        }

        /** Starts the flywheels and finishes right away. They keep spinning while the robot drives. */
        public Action spinUp() {
            return new InstantAction(() -> setRpm(TARGET_RPM));
        }

        /** Stops the flywheels. */
        public Action stop() {
            return new InstantAction(() -> setRpm(0));
        }

        /** Waits until the flywheels are up to speed (or the timeout), then flicks the tipper to fire. */
        public Action shoot() {
            return new SequentialAction(
                    new WaitUntilAtSpeed(),
                    new InstantAction(() -> tipper.setPosition(TIPPER_FIRE)),
                    new SleepAction(FIRE_TIME_SEC),
                    new InstantAction(() -> tipper.setPosition(TIPPER_REST)),
                    new SleepAction(0.15)
            );
        }

        /**
         * A custom Action. Road Runner calls run() over and over (every few milliseconds) until it returns false.
         *   return true  = "not done yet, call me again"
         *   return false = "done, move on"
         * Never use sleep() or a while loop inside run(): it would freeze everything else, including driving.
         */
        private class WaitUntilAtSpeed implements Action {
            private ElapsedTime timer = null;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                if (timer == null) {
                    timer = new ElapsedTime(); // first call: start the timeout clock
                }
                boolean ready = atSpeed();
                packet.put("shooter at speed", ready);
                return !ready && timer.seconds() < SPIN_UP_TIMEOUT_SEC;
            }
        }
    }

    /** The intake motor, as Road Runner Actions. Same settings as botAutonomous. */
    public static class Intake {
        private static final double POWER = 1.0;

        private final DcMotorEx motor;

        public Intake(HardwareMap hardwareMap) {
            motor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // If the intake runs backwards, uncomment:
            // motor.setDirection(DcMotorSimple.Direction.REVERSE);
        }

        public Action on() {
            return new InstantAction(() -> motor.setPower(POWER));
        }

        public Action off() {
            return new InstantAction(() -> motor.setPower(0));
        }
    }
}
