package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

/**
 * Intake + Shooter Motor Test: runs the two intake motors and the spin (shooter) motor ONE AT A TIME,
 * so you can see which way each one turns and that it works. The drive never moves.
 *
 * It uses OB TeleOp Consolidated's own names and directions (INTAKE_LEFT_DIRECTION,
 * INTAKE_RIGHT_DIRECTION, MOTOR_DIRECTION, read from that file), so what you see here is what the
 * TeleOp does. If a motor turns the wrong way here, flip its direction in OBTeleOp_Consolidated.java
 * (and the intake ones in the autos too).
 *
 * PUT THE ROBOT ON A STAND (wheels off the floor) and keep hands away from the rollers and the flywheel.
 *
 * Gamepad 1:
 *   A (hold)            intakeLeft only   (in the TeleOp: RT)
 *   B (hold)            intakeRight only  (in the TeleOp: runs while the spin is on)
 *   Y (hold)            both intake motors
 *   RB (hold)           with A / B / Y: run them BACKWARDS (out)
 *   X (press)           spin motor ON / OFF at the test RPM (it ramps up like the TeleOp, coasts down)
 *   D-pad up / down     test RPM +/- 250 (500 to 6000)
 *   D-pad right / left  intake power +/- 0.1 (0.1 to 1.0)
 *
 * Driver Hub, for each motor: the power sent, its speed (encoder ticks per second; + means it turns the
 * way its direction setting calls forward), and its current in amps. An intake motor with power but
 * about 0 speed and high current is stalled or fighting the other motor: let go right away.
 * (An intake motor with no encoder cable shows 0 speed even when it turns: watch the roller instead.)
 */
@TeleOp(name = "Intake + Shooter Motor Test", group = "Test")
public class IntakeShooterMotorTest extends LinearOpMode {

    private static final double RPM_STEP = 250.0;
    private static final double MIN_TEST_RPM = 500.0;
    private static final double POWER_STEP = 0.1;
    private static final double MIN_POWER = 0.1;

    private DcMotorEx intakeLeft, intakeRight, spin;
    private double testRpm = ShooterRpmTable.DEFAULT_RPM;   // 3800, the TeleOp's speed with no distance
    private double intakePower = 1.0;                       // the TeleOp's INTAKE_POWER
    private boolean spinOn = false;
    private final ShooterRpmTable.SpinRamp spinRamp = new ShooterRpmTable.SpinRamp();
    private double sentRpm = 0.0;
    private double leftPower = 0.0, rightPower = 0.0;

    // Last loop's buttons, so a press counts once
    private boolean prevX, prevUp, prevDown, prevLeft, prevRight;

    @Override
    public void runOpMode() {
        intakeLeft = intakeMotor(OBTeleOp_Consolidated.INTAKE_LEFT_NAME, OBTeleOp_Consolidated.INTAKE_LEFT_DIRECTION);
        intakeRight = intakeMotor(OBTeleOp_Consolidated.INTAKE_RIGHT_NAME, OBTeleOp_Consolidated.INTAKE_RIGHT_DIRECTION);

        spin = hardwareMap.tryGet(DcMotorEx.class, OBTeleOp_Consolidated.MOTOR_NAME);
        if (spin != null) {
            spin.setDirection(OBTeleOp_Consolidated.MOTOR_DIRECTION);
            spin.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            spin.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            ShooterRpmTable.applySpinPidf(spin);   // the same speed control as the TeleOp
            spin.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            spin.setMotorDisable();   // output off: coasts
        }

        while (opModeInInit()) {
            telemetry.addLine("Intake + Shooter Motor Test. ROBOT ON A STAND, hands clear. Then press START.");
            addMissingWarnings();
            addControls();
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;
        prevX = gamepad1.x;   // an X held at START doesn't count

        while (opModeIsActive()) {
            readButtons();
            updateIntake();
            updateSpin();
            showTelemetry();
        }

        setIntake(0.0, 0.0);
        if (spin != null) spin.setMotorDisable();   // coast down (setPower(0) would brake the flywheel hard)
    }

    private DcMotorEx intakeMotor(String name, DcMotorSimple.Direction direction) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) return null;
        m.setDirection(direction);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // plain power, like the TeleOp (still reads speed)
        m.setPower(0.0);
        return m;
    }

    private void readButtons() {
        boolean x = gamepad1.x, up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        if (x && !prevX) spinOn = !spinOn;
        if (up && !prevUp) testRpm = Math.min(testRpm + RPM_STEP, OBTeleOp_Consolidated.MAX_RPM);
        if (down && !prevDown) testRpm = Math.max(testRpm - RPM_STEP, MIN_TEST_RPM);
        if (right && !prevRight) intakePower = Math.min(round1(intakePower + POWER_STEP), 1.0);
        if (left && !prevLeft) intakePower = Math.max(round1(intakePower - POWER_STEP), MIN_POWER);
        prevX = x; prevUp = up; prevDown = down; prevLeft = left; prevRight = right;
    }

    private void updateIntake() {
        double p = gamepad1.right_bumper ? -intakePower : intakePower;
        boolean both = gamepad1.y;
        double l = (gamepad1.a || both) ? p : 0.0;
        double r = (gamepad1.b || both) ? p : 0.0;
        setIntake(l, r);
    }

    private void setIntake(double l, double r) {
        leftPower = intakeLeft == null ? 0.0 : l;
        rightPower = intakeRight == null ? 0.0 : r;
        if (intakeLeft != null) intakeLeft.setPower(leftPower);
        if (intakeRight != null) intakeRight.setPower(rightPower);
    }

    private void updateSpin() {
        if (spin == null) return;
        if (spinOn) {
            sentRpm = spinRamp.next(testRpm, actualRpm());   // rises gradually, like the TeleOp
            spin.setVelocity(sentRpm * OBTeleOp_Consolidated.TICKS_PER_REV / 60.0);
        } else if (sentRpm != 0.0) {   // just turned off: once, not every loop
            spin.setMotorDisable();
            spinRamp.stop();
            sentRpm = 0.0;
        }
    }

    private double actualRpm() {
        return spin == null ? 0.0 : spin.getVelocity() * 60.0 / OBTeleOp_Consolidated.TICKS_PER_REV;
    }

    private void showTelemetry() {
        addMissingWarnings();
        telemetry.addLine(String.format(Locale.US, "Intake power %.1f (D-pad left/right) %s", intakePower,
                gamepad1.right_bumper ? "| RB: BACKWARDS" : ""));
        telemetry.addData("intakeLeft  (A)", motorLine(intakeLeft, leftPower, OBTeleOp_Consolidated.INTAKE_LEFT_DIRECTION));
        telemetry.addData("intakeRight (B)", motorLine(intakeRight, rightPower, OBTeleOp_Consolidated.INTAKE_RIGHT_DIRECTION));
        if (spin != null) {
            telemetry.addData("spinMotor   (X)", String.format(Locale.US, "%s | test %.0f RPM (D-pad up/down) | sent %.0f | actual %.0f | %.1f A | %s",
                    spinOn ? "ON" : "OFF (coasting)", testRpm, spinOn ? sentRpm : 0.0, actualRpm(),
                    spin.getCurrent(CurrentUnit.AMPS), OBTeleOp_Consolidated.MOTOR_DIRECTION));
            if (spinOn && sentRpm >= testRpm && actualRpm() < -100.0) {
                telemetry.addLine("!! spinMotor turns BACKWARDS: flip MOTOR_DIRECTION in OBTeleOp_Consolidated.java");
            }
        }
        addControls();
        telemetry.update();
    }

    private static String motorLine(DcMotorEx m, double power, DcMotorSimple.Direction dir) {
        if (m == null) return "NOT IN THE ROBOT CONFIGURATION";
        return String.format(Locale.US, "power %+.1f | speed %+.0f ticks/s | %.1f A | %s",
                power, m.getVelocity(), m.getCurrent(CurrentUnit.AMPS), dir);
    }

    private void addMissingWarnings() {
        if (intakeLeft == null) telemetry.addLine("!! No \"" + OBTeleOp_Consolidated.INTAKE_LEFT_NAME + "\" motor in the Robot Configuration");
        if (intakeRight == null) telemetry.addLine("!! No \"" + OBTeleOp_Consolidated.INTAKE_RIGHT_NAME + "\" motor in the Robot Configuration");
        if (spin == null) telemetry.addLine("!! No \"" + OBTeleOp_Consolidated.MOTOR_NAME + "\" motor in the Robot Configuration");
    }

    private void addControls() {
        telemetry.addLine("A intakeLeft | B intakeRight | Y both | RB + A/B/Y = backwards");
        telemetry.addLine("X spin ON/OFF | D-pad up/down RPM | D-pad left/right intake power");
        telemetry.addLine("Wrong way? Flip it in OBTeleOp_Consolidated.java (intake: autos too).");
    }

    private static double round1(double v) {
        return Range.clip(Math.round(v * 10.0) / 10.0, 0.0, 1.0);
    }
}
