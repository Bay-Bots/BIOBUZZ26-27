package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;

import java.util.ArrayList;
import java.util.List;

/**
 * Shared by tuning steps 4-6. Drives the four motors and records, every loop: the time, the motor
 * power, the battery voltage, both pod counts and the turn rate from the Pinpoint.
 */
final class RampRecorder {
    final MecanumDrive drive;
    private final GoBildaPinpointDriver pinpoint;
    private final int parSign, perpSign;
    private final ElapsedTime clock = new ElapsedTime();

    final List<Double> times = new ArrayList<>();
    final List<Double> powers = new ArrayList<>();
    final List<Double> voltages = new ArrayList<>();
    final List<Double> parTicks = new ArrayList<>();
    final List<Double> perpTicks = new ArrayList<>();
    final List<Double> turnRates = new ArrayList<>();

    RampRecorder(HardwareMap hardwareMap) {
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        PinpointLocalizer localizer = (PinpointLocalizer) drive.localizer;
        pinpoint = localizer.driver;
        // The Pinpoint's raw pod counts ignore its direction setting, so the directions from
        // PinpointLocalizer are applied here (the same way Road Runner's own tuners do it).
        parSign = localizer.initialParDirection == GoBildaPinpointDriver.EncoderDirection.REVERSED ? -1 : 1;
        perpSign = localizer.initialPerpDirection == GoBildaPinpointDriver.EncoderDirection.REVERSED ? -1 : 1;
    }

    /** Waits up to 2 seconds for the Pinpoint to be ready. Returns false if it never was. */
    boolean waitForPinpoint(LinearOpMode opMode) {
        ElapsedTime wait = new ElapsedTime();
        while (opMode.opModeIsActive() && wait.seconds() < 2) {
            pinpoint.update();
            if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
                return true;
            }
            opMode.sleep(20);
        }
        return false;
    }

    void startClock() {
        clock.reset();
    }

    double seconds() {
        return clock.seconds();
    }

    void setPowers(double leftFront, double leftBack, double rightBack, double rightFront) {
        drive.leftFront.setPower(leftFront);
        drive.leftBack.setPower(leftBack);
        drive.rightBack.setPower(rightBack);
        drive.rightFront.setPower(rightFront);
    }

    void stopMotors() {
        setPowers(0, 0, 0, 0);
    }

    /** Reads the battery and the Pinpoint, and stores one sample. power = what was just sent. */
    void sample(double power) {
        double voltage = drive.voltageSensor.getVoltage();
        double before = clock.seconds();
        pinpoint.update();
        double after = clock.seconds();

        times.add(0.5 * (before + after));
        powers.add(power);
        voltages.add(voltage);
        parTicks.add((double) (parSign * pinpoint.getEncoderX()));
        perpTicks.add((double) (perpSign * pinpoint.getEncoderY()));
        turnRates.add(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
    }

    /** Inches the forward pod has rolled since the first sample (+ = forward). */
    double forwardInches() {
        return travel(parTicks);
    }

    /** Inches the sideways pod has rolled since the first sample (+ = left). */
    double leftInches() {
        return travel(perpTicks);
    }

    /** Latest turn rate, rad/s (+ = turning left). */
    double turnRate() {
        return turnRates.isEmpty() ? 0 : turnRates.get(turnRates.size() - 1);
    }

    private static double travel(List<Double> ticks) {
        if (ticks.isEmpty()) return 0;
        return (ticks.get(ticks.size() - 1) - ticks.get(0)) * MecanumDrive.PARAMS.inPerTick;
    }

    double[] array(List<Double> values) {
        return RampMath.toArray(values);
    }

    /** Shows a problem on the Driver Hub until STOP is pressed. */
    static void showProblem(LinearOpMode opMode, Telemetry telemetry, String problem) {
        telemetry.addLine("PROBLEM: " + problem);
        telemetry.addLine();
        telemetry.addLine("Nothing to copy. Fix it, then run this step again.");
        telemetry.update();
        while (opMode.opModeIsActive()) {
            opMode.idle();
        }
    }

    /** One line saying how trustworthy a fit is. */
    static String quality(double rSquared) {
        String verdict = rSquared >= 0.95 ? "good" : rSquared >= 0.85 ? "OK" : "poor: run it again";
        return String.format(java.util.Locale.US, "Fit quality: %.2f (%s)", rSquared, verdict);
    }

    /** Keeps the results on the Driver Hub screen until STOP is pressed. */
    static void holdScreen(LinearOpMode opMode) {
        while (opMode.opModeIsActive()) {
            opMode.idle();
        }
    }
}
