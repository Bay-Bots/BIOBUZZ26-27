// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/OBTeleOp_Consolidated.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

/*
 * OB TeleOp Consolidated
 * The mecanum drive, the Limelight tag lock with auto RPM, and the two-motor intake, together in
 * one TeleOp. Everything is on gamepad1.
 *
 * BUTTONS (gamepad1)
 *   Left stick            drive and strafe
 *   Right stick           turn
 *   X (hold)              fast mode
 *   Right trigger (RT)    hold: run the intake
 *   Right bumper (RB)     hold: run the intake backwards (wins if RT is held too)
 *   Left trigger (LT)     press: start the motor spin
 *   Left bumper (LB)      press: stop the motor spin (it coasts down)
 *   The camera turret needs no buttons: it finds the tags and aims at them by itself.
 *
 * DRIVE - the drive from "OB TeleOp + Shooter (Velocity)", copied here unchanged: RobotStructure's
 *   motor setup and driveFromGamepad(), and the X fast mode from that TeleOp's loop. The only
 *   thing left out is RobotStructure looking up the trap servos ("servoTrapLeft" and
 *   "servoTrapRight"), which this TeleOp does not use. Because it is a copy, changing
 *   RobotStructure later does not change this TeleOp.
 *
 * PART A - LIMELIGHT TAG LOCK and PART B - AUTO RPM FROM TAG DISTANCE: TagLockAndAutoRpm. That
 *   class is the one copy of the turret and spin motor code: the autos and the test TeleOps run the
 *   same code, so they all aim the same way. All their settings are there, and the Driver Hub lines
 *   are explained there.
 *   From Play, the turret searches back and forth until it sees AprilTag 30-37, turns to aim at the
 *   middle of the Cell above that row of tags, and stays locked on. The RGB light shows red while
 *   searching, yellow while turning to aim, green when locked, and is off while the Limelight is not
 *   sending data. At Init the turret goes to its start: 180 degrees of turret from servo position 0,
 *   and it turns up to 180 degrees each way from there.
 *   The motor spin does not start until you press LT, and LB stops it. While it spins, its speed comes
 *   from the DISTANCE -> RPM table for the distance to the middle of the row. "Ready to shoot" on the
 *   Driver Hub says YES when the turret is locked on and the motor is up to speed: hold RT then.
 *
 * INTAKE - two motors that always get the same power: RT runs them, RB runs them backwards.
 *
 * Robot Configuration:
 *   - Drive motors                                 "motorFrontRight", "motorFrontLeft",
 *                                                  "motorBackRight", "motorBackLeft"
 *   - Limelight 3A                                 "limelight" (see TagLockAndAutoRpm's LIMELIGHT_IP:
 *                                                  it works even if this one goes missing)
 *   - goBILDA 5-turn servo that turns the turret   "camServo"
 *   - goBILDA 6000 RPM motor (the motor spin)      "spinMotor"
 *   - goBILDA RGB Indicator Light (optional)       "rgbLight"
 *   - The two intake motors                        "intakeLeft", "intakeRight"
 *
 * Before the first run, check the intake motor directions (INTAKE_LEFT_DIRECTION and
 * INTAKE_RIGHT_DIRECTION below), and look at the Driver Hub's "Row check" line with two tags of a
 * row in view.
 */
@TeleOp(name = "OB TeleOp Consolidated", group = "OB")
public class OBTeleOp_Consolidated extends LinearOpMode {

    // =========================
    // Hardware names (must match the Robot Configuration). The drive motor names are in
    // initDrive(), the same as in RobotStructure. The turret's are in TagLockAndAutoRpm.
    // =========================
    private static final String INTAKE_LEFT_NAME  = "intakeLeft";
    private static final String INTAKE_RIGHT_NAME = "intakeRight";

    // =========================
    // Buttons (the intake and motor spin buttons are read in intakeInHeld() and the methods
    // after it, so that is the place to change them)
    // =========================
    // A trigger counts as pressed once it is pushed in past this far (0 = let go, 1 = all the way)
    private static final double TRIGGER_PRESSED = 0.5;

    private static final String BUTTONS_TEXT = "RT intake | RB intake backwards | LT start spin | LB stop spin | X fast";

    // =========================
    // DRIVE (copied from RobotStructure, unchanged)
    // =========================
    // --- Tunables ---
    private static final double DEADBAND = 0.05;  // stick deadzone
    private static final double EXPO_DRIVE = 2.0; // >1 softens low-end; 1.0 = linear

    // +20% turning speed
    private static final double TURN_BOOST = 1.20;

    // =========================
    // INTAKE
    // =========================
    // Power for RT (in) and RB (backwards), from 0 to 1
    private static final double INTAKE_POWER         = 1.0;
    private static final double INTAKE_REVERSE_POWER = 1.0;

    // Which way each intake motor turns. CHECK THESE BEFORE THE FIRST RUN, with the robot on a
    // stand: hold RT and watch both motors. Flip the one that turns the wrong way. If RT pushes
    // game pieces out instead of pulling them in, flip both. If the two motors turn the same
    // roller (geared or chained together) and one is set the wrong way, they fight each other and
    // the intake hums without turning: let go of RT right away and flip one of them.
    private static final DcMotorSimple.Direction INTAKE_LEFT_DIRECTION  = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction INTAKE_RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;

    // =========================
    // Hardware
    // =========================
    // DRIVE
    private DcMotorEx motorFrontRight;
    private DcMotorEx motorFrontLeft;
    private DcMotorEx motorBackRight;
    private DcMotorEx motorBackLeft;

    // INTAKE
    private DcMotorEx intakeLeft;
    private DcMotorEx intakeRight;

    // PART A and PART B: the turret tag lock and the motor spin
    private TagLockAndAutoRpm aim;

    // =========================
    // State (for the Driver Station)
    // =========================
    private double driveSpeedMult = 0.8;              // the drive's speedMult on the last loop
    private double intakePower = 0.0;                 // the power the intake motors were last given
    private boolean prevSpinStart = false;            // LT on the last loop

    @Override
    public void runOpMode() {
        // DRIVE
        initDrive();

        // INTAKE. BRAKE so the rollers stop right away when you let go.
        intakeLeft = hardwareMap.get(DcMotorEx.class, INTAKE_LEFT_NAME);
        intakeRight = hardwareMap.get(DcMotorEx.class, INTAKE_RIGHT_NAME);
        intakeLeft.setDirection(INTAKE_LEFT_DIRECTION);
        intakeRight.setDirection(INTAKE_RIGHT_DIRECTION);
        intakeLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setIntakePower(0.0);

        // PART A and PART B. The turret goes to its start position, and the Limelight starts.
        aim = new TagLockAndAutoRpm(hardwareMap);

        // Send telemetry often so the Driver Station keeps up with the camera
        telemetry.setMsTransmissionInterval(11);

        // Until Play: show whether the Limelight is sending data. Nothing waits for it: if it is
        // still booting, Play works anyway and the turret starts once the data comes.
        while (opModeInInit()) {
            aim.readCameraOnly();
            telemetry.addData("Status", "Ready. Press Play to drive. LT starts the motor spin.");
            telemetry.addData("Limelight", aim.limelightStatus());
            telemetry.addData("Limelight sees tags", tagsText(aim.tagIdsInView()));
            telemetry.addData("Table", aim.tableText());
            telemetry.addLine(BUTTONS_TEXT);
            telemetry.update();
            sleep(50);
        }

        // The motor spin stays off until LT is pressed. Don't count an LT that was already held
        // when Play was pressed.
        prevSpinStart = spinStartHeld();

        while (opModeIsActive()) {
            // DRIVE
            updateDrive();

            // PART B buttons: LT starts the motor spin, LB stops it (stop wins)
            boolean start = spinStartHeld();
            if (spinStopHeld()) aim.spinOff();
            else if (start && !prevSpinStart) aim.spinOn();
            prevSpinStart = start;

            // PART A and PART B: aim the turret, set the light and the motor speed
            aim.update();

            // INTAKE (RT runs it, RB runs it backwards)
            updateIntake();

            showTelemetry();
        }

        setDriverPowerZERO();
        setIntakePower(0.0);
        aim.stop();
    }

    // =====================================================================================
    // BUTTONS for the intake and the motor spin
    // =====================================================================================
    private boolean intakeInHeld()  { return gamepad1.right_trigger > TRIGGER_PRESSED; }  // RT
    private boolean intakeOutHeld() { return gamepad1.right_bumper; }                     // RB
    private boolean spinStartHeld() { return gamepad1.left_trigger > TRIGGER_PRESSED; }   // LT
    private boolean spinStopHeld()  { return gamepad1.left_bumper; }                      // LB

    // =====================================================================================
    // DRIVE - copied from RobotStructure and OB TeleOp + Shooter, unchanged
    // =====================================================================================

    /** RobotStructure.init(), without the trap servos. */
    private void initDrive() {
        motorFrontRight = hardwareMap.get(DcMotorEx.class, "motorFrontRight");
        motorFrontLeft  = hardwareMap.get(DcMotorEx.class, "motorFrontLeft");
        motorBackRight  = hardwareMap.get(DcMotorEx.class, "motorBackRight");
        motorBackLeft   = hardwareMap.get(DcMotorEx.class, "motorBackLeft");

        // Make +power = forward for all wheels. Adjust if needed for your build.
        motorFrontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        motorBackRight.setDirection(DcMotorSimple.Direction.REVERSE);

        motorFrontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorFrontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorBackLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorBackRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /** The drive code from OB TeleOp + Shooter's loop(), unchanged: hold X for fast mode. */
    private void updateDrive() {
        boolean squaredInputs = true;
        double speedMult = 0.8;
        if (gamepad1.x) {
            speedMult = 1.5;
            if (!gamepad1.x) {
                speedMult = 0.8;
            }
        } else {
            speedMult = 0.8;
        }
        driveFromGamepad(gamepad1, squaredInputs, speedMult);

        driveSpeedMult = speedMult;   // for the Driver Station
    }

    /**
     * Drive from a gamepad (left stick = translation, right stick X = turn).
     *
     * @param gp the driver gamepad
     * @param squaredInputs true to apply exponential shaping (smoother low speed)
     * @param speedMult overall speed scale (e.g., 1.0 normal, 0.4 slow)
     */
    private void driveFromGamepad(Gamepad gp, boolean squaredInputs, double speedMult) {
        // FTC convention: +y forward, +x right, +r CCW

        // CHANGE #1: flip front/back driving
        double y = -gp.left_stick_y;

        double x = -gp.left_stick_x;   // strafe
        double r = -gp.right_stick_x;  // rotate

        // Deadband
        y = applyDeadband(y, DEADBAND);
        x = applyDeadband(x, DEADBAND);
        r = applyDeadband(r, DEADBAND);

        // Expo shaping (optional)
        if (squaredInputs) {
            y = expo(y, EXPO_DRIVE);
            x = expo(x, EXPO_DRIVE);
            r = expo(r, EXPO_DRIVE);
        }

        // CHANGE #3: increase turn speed by +20%
        r *= TURN_BOOST;

        // Apply speed scale
        y *= speedMult;
        x *= speedMult;
        r *= speedMult;

        // Mecanum mixer
        driveCartesian(x, y, r);
    }

    /** Direct power set by wheel (already normalized/clipped by caller). */
    private void setDriverMotorPower(double frontRight, double frontLeft,
                                     double backRight, double backLeft) {
        motorFrontRight.setPower(Range.clip(frontRight, -1, 1));
        motorFrontLeft.setPower(Range.clip(frontLeft,  -1, 1));
        motorBackRight.setPower(Range.clip(backRight,  -1, 1));
        motorBackLeft.setPower(Range.clip(backLeft,    -1, 1));
    }

    /** Stop all drive motors. */
    private void setDriverPowerZERO() {
        setDriverMotorPower(0, 0, 0, 0);
    }

    /** Standard mecanum cartesian mixer with normalization. */
    private void driveCartesian(double x, double y, double r) {
        double fl = y + x + r;
        double fr = y - x - r;
        double bl = y - x + r;
        double br = y + x - r;

        // Normalize so the max magnitude is 1.0
        double max = Math.max(1.0,
                Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br))));

        // IMPORTANT: map computed wheel powers to the correct motors.
        // setDriverMotorPower(frontRight, frontLeft, backRight, backLeft)
        setDriverMotorPower(fr / max, fl / max, br / max, bl / max);
    }

    private static double applyDeadband(double v, double d) {
        return (Math.abs(v) < d) ? 0.0 : v;
    }

    /** expo = sign(x)*|x|^p; p>=1.0 */
    private static double expo(double v, double p) {
        double s = Math.signum(v);
        return s * Math.pow(Math.abs(v), p);
    }

    // =====================================================================================
    // INTAKE - RT runs it, RB runs it backwards. RB wins if both are held, so a stuck game piece
    // can be pushed back out without letting go of RT first.
    // =====================================================================================
    private void updateIntake() {
        if (intakeOutHeld()) {
            setIntakePower(-INTAKE_REVERSE_POWER);
        } else if (intakeInHeld()) {
            setIntakePower(INTAKE_POWER);
        } else {
            setIntakePower(0.0);
        }
    }

    /** Both intake motors always get the same power. */
    private void setIntakePower(double power) {
        intakePower = power;
        intakeLeft.setPower(power);
        intakeRight.setPower(power);
    }


    // =====================================================================================
    // Telemetry (all parts)
    // =====================================================================================
    private void showTelemetry() {
        // DRIVE and INTAKE
        telemetry.addData("Drive", driveSpeedMult > 1.0 ? "FAST (X held)" : "normal");
        telemetry.addData("Intake", intakePower > 0.0 ? "IN (RT)" : intakePower < 0.0 ? "BACKWARDS (RB)" : "off");

        // PART A and PART B
        telemetry.addLine();
        aim.addTelemetry(telemetry);

        telemetry.addLine();
        telemetry.addLine(BUTTONS_TEXT);

        telemetry.update();
    }

    private static String tagsText(List<Integer> tags) {
        return tags.isEmpty() ? "none" : tags.toString();
    }
}
