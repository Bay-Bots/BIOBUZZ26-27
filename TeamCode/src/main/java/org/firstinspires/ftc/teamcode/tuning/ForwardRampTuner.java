package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Locale;

/**
 * Tuning step 4 (Forward Ramp): finds kS and kV and shows them on the Driver Hub.
 *
 * The robot drives forward with slowly rising power and stops by itself after STOP_AFTER_INCHES
 * (or when you press B). Then the robot does the fit itself (RampMath), so no laptop is needed.
 * This replaces Road Runner's ForwardRampLogger and its forward-ramp web page.
 */
public final class ForwardRampTuner extends LinearOpMode {
    public static double POWER_PER_SEC = 0.1;
    public static double POWER_MAX = 0.9;
    public static double STOP_AFTER_INCHES = 66;
    /** Samples slower than this (in/s) are left out: the robot hasn't really started moving yet. */
    public static double MIN_SPEED = 2;
    /** Never drive longer than this (seconds), whatever happens. */
    public static double MAX_SECONDS = 12;

    @Override
    public void runOpMode() {
        RampRecorder rec = new RampRecorder(hardwareMap);

        telemetry.addLine("Step 4: Forward Ramp (finds kS and kV)");
        telemetry.addLine("Needs 8 ft of clear floor IN FRONT of the robot.");
        telemetry.addLine(String.format(Locale.US,
                "Press START. The robot speeds up and stops by itself after %.0f in.", STOP_AFTER_INCHES));
        telemetry.addLine("Press B on gamepad 1 to stop it early.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;
        if (!rec.waitForPinpoint(this)) {
            RampRecorder.showProblem(this, telemetry,
                    "The Pinpoint isn't responding. Check its cable and that the config name is \"pinpoint\".");
            return;
        }

        String problem = null;
        rec.startClock();
        while (opModeIsActive()) {
            double power = Math.min(POWER_PER_SEC * rec.seconds(), POWER_MAX);
            rec.setPowers(power, power, power, power);
            rec.sample(power);

            double traveled = rec.forwardInches();
            telemetry.addLine(String.format(Locale.US, "Driving forward: %.0f of %.0f in", traveled, STOP_AFTER_INCHES));
            telemetry.addLine("Press B to stop early.");
            telemetry.update();

            if (traveled >= STOP_AFTER_INCHES || gamepad1.b || rec.seconds() > MAX_SECONDS) {
                break;
            }
            if (traveled < -3) {
                problem = "The forward pod counts backward. Redo step 2.";
                break;
            }
            if (rec.seconds() > 4 && traveled < 1) {
                problem = "The robot isn't moving forward, or the forward pod isn't counting. Check steps 1-3.";
                break;
            }
        }
        rec.stopMotors();
        if (!opModeIsActive()) return;
        if (problem != null) {
            RampRecorder.showProblem(this, telemetry, problem);
            return;
        }

        RampMath.ForwardResult r = RampMath.forwardRamp(rec.array(rec.times), rec.array(rec.powers),
                rec.array(rec.voltages), rec.array(rec.parTicks), MecanumDrive.PARAMS.inPerTick, MIN_SPEED);
        if (r.problem != null) {
            RampRecorder.showProblem(this, telemetry, r.problem);
            return;
        }

        telemetry.addLine("DONE. In MecanumDrive.java (Params), set:");
        telemetry.addLine(String.format(Locale.US, "    kS = %.4f", r.kS));
        telemetry.addLine(String.format(Locale.US, "    kV = %.7f", r.kV));
        telemetry.addLine();
        telemetry.addLine(RampRecorder.quality(r.fit.rSquared));
        telemetry.addLine(String.format(Locale.US, "Top speed reached: %.0f in/s", r.topSpeed));
        telemetry.addLine("Then deploy, and do step 5.");
        telemetry.update();
        RampRecorder.holdScreen(this);
    }
}
