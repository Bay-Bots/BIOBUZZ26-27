// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/LimelightTagLockRpmStepUp.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

/*
 * Limelight Tag Lock + Motor RPM Step Up, with the intake: for finding the DISTANCE -> RPM table.
 *
 * PART A - LIMELIGHT TAG LOCK (automatic, no buttons)
 *   TagLockAndAutoRpm, the same turret code as OB TeleOp Consolidated and the autos: at Init the
 *   turret goes to its start (180 degrees of turret from servo position 0); from Play it sweeps up to
 *   180 degrees each way looking for AprilTag 30-37, aims at the middle of the Cell above that row,
 *   and stays locked on. Light: red = searching, yellow = aligning, green = locked, off = no data.
 *
 * PART B - MOTOR RPM STEP UP (gamepad1) for a goBILDA 6000 RPM motor
 *   When you press PLAY the motor spins up to 2500 RPM. One step per press:
 *     - A:               +100 RPM (caps at 6000 RPM)
 *     - B:               -100 RPM (bottoms out at 100 RPM; use Dpad down to fully stop)
 *     - Dpad down:       STOP (motor coasts down)
 *     - A while stopped: restart at 2500 RPM
 *   The Driver Station also shows the floor distance to the middle of the row, measured exactly the
 *   way the TeleOp and the autos measure it. To fill in the DISTANCE -> RPM table: at each distance,
 *   step the RPM until the shots land, then write down the floor distance and the target RPM.
 *
 * PART C - INTAKE (gamepad1), two motors that always get the same power
 *     - Right trigger (RT), hold:  run the intake
 *     - Right bumper (RB), hold:   run the intake backwards (wins if RT is held too)
 *
 * Robot Configuration: Limelight 3A "limelight", turret servo "camServo", motor "spinMotor", the
 * optional RGB light "rgbLight", and the intake motors "intakeLeft" and "intakeRight".
 */
@TeleOp(name = "Limelight Tag Lock + RPM Step Up", group = "Test")
public class LimelightTagLockRpmStepUp extends LinearOpMode {

    private static final String INTAKE_LEFT_NAME  = "intakeLeft";
    private static final String INTAKE_RIGHT_NAME = "intakeRight";

    private static final String BUTTONS_TEXT = "A: +100 | B: -100 | Dpad down: STOP | RT: intake | RB: intake backwards";

    // PART B: motor speeds
    private static final double START_RPM = 2500.0;
    private static final double STEP_RPM  = 100.0;
    private static final double MIN_RPM   = 100.0;  // lowest B can step down to while running
    private static final double MAX_RPM   = 6000.0;

    // PART C: intake (the same settings as OB TeleOp Consolidated; changing them there does not
    // change this program)
    private static final double TRIGGER_PRESSED = 0.5;
    private static final double INTAKE_POWER         = 1.0;
    private static final double INTAKE_REVERSE_POWER = 1.0;
    private static final DcMotorSimple.Direction INTAKE_LEFT_DIRECTION  = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction INTAKE_RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;

    private DcMotorEx intakeLeft;
    private DcMotorEx intakeRight;
    private double intakePower = 0.0;

    @Override
    public void runOpMode() {
        intakeLeft = hardwareMap.get(DcMotorEx.class, INTAKE_LEFT_NAME);
        intakeRight = hardwareMap.get(DcMotorEx.class, INTAKE_RIGHT_NAME);
        intakeLeft.setDirection(INTAKE_LEFT_DIRECTION);
        intakeRight.setDirection(INTAKE_RIGHT_DIRECTION);
        intakeLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setIntakePower(0.0);

        // The turret goes to its start position, and the Limelight starts
        TagLockAndAutoRpm aim = new TagLockAndAutoRpm(hardwareMap);

        telemetry.setMsTransmissionInterval(11);

        while (opModeInInit()) {
            aim.readCameraOnly();
            telemetry.addData("Status", "Ready. Press Play to search for AprilTag 30-37");
            telemetry.addData("Limelight", aim.limelightStatus());
            telemetry.addData("Limelight sees tags", aim.tagIdsInView().isEmpty() ? "none" : aim.tagIdsInView());
            telemetry.addLine("Motor starts at 2500 RPM on Play");
            telemetry.addLine(BUTTONS_TEXT);
            telemetry.update();
            sleep(50);
        }

        // Motor starts at START_RPM. Don't count a button that was already held when Play was pressed.
        double targetRpm = START_RPM;
        boolean motorStopped = false;
        boolean prevA = gamepad1.a;
        boolean prevB = gamepad1.b;

        while (opModeIsActive()) {
            // PART B: A +100, B -100, Dpad down stop, A while stopped restarts at START_RPM
            boolean a = gamepad1.a;
            boolean b = gamepad1.b;
            boolean aPressed = a && !prevA;
            boolean bPressed = b && !prevB;
            prevA = a;
            prevB = b;

            if (gamepad1.dpad_down) {
                motorStopped = true;                     // stop wins
            } else if (motorStopped) {
                if (aPressed) {
                    targetRpm = START_RPM;
                    motorStopped = false;
                }
            } else {
                if (aPressed) targetRpm += STEP_RPM;
                if (bPressed) targetRpm -= STEP_RPM;
                targetRpm = Range.clip(targetRpm, MIN_RPM, MAX_RPM);
            }
            if (motorStopped) aim.spinOff();
            else aim.spinAt(targetRpm);

            // PART A (and the motor speed set above)
            aim.update();

            // PART C: RT runs the intake, RB runs it backwards (RB wins)
            if (gamepad1.right_bumper) setIntakePower(-INTAKE_REVERSE_POWER);
            else if (gamepad1.right_trigger > TRIGGER_PRESSED) setIntakePower(INTAKE_POWER);
            else setIntakePower(0.0);

            aim.addTelemetry(telemetry);
            if (!motorStopped && targetRpm >= MAX_RPM) telemetry.addLine("At max (6000 RPM)");
            if (!motorStopped && targetRpm <= MIN_RPM) telemetry.addLine("At min (100 RPM) - Dpad down to stop");
            telemetry.addLine();
            telemetry.addData("Intake", intakePower > 0.0 ? "IN (RT)" : intakePower < 0.0 ? "BACKWARDS (RB)" : "off");
            telemetry.addLine(BUTTONS_TEXT);
            telemetry.update();
        }

        setIntakePower(0.0);
        aim.stop();
    }

    /** Both intake motors always get the same power. */
    private void setIntakePower(double power) {
        intakePower = power;
        intakeLeft.setPower(power);
        intakeRight.setPower(power);
    }
}
