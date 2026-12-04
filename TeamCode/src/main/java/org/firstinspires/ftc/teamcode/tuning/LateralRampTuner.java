package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Locale;

/**
 * Tuning step 5 (Lateral Ramp): finds lateralInPerTick and shows it on the Driver Hub.
 *
 * The robot strafes LEFT with slowly rising power and stops by itself after STOP_AFTER_INCHES
 * (or when you press B). Needs kS and kV from step 4. This replaces Road Runner's
 * LateralRampLogger and its lateral-ramp web page.
 */
public final class LateralRampTuner extends LinearOpMode {
    public static double POWER_PER_SEC = 0.1;
    public static double POWER_MAX = 0.9;
    public static double STOP_AFTER_INCHES = 66;
    /** Samples slower than this (in/s) are left out: the robot hasn't really started moving yet. */
    public static double MIN_SPEED = 2;
    /** Never drive longer than this (seconds), whatever happens. */
    public static double MAX_SECONDS = 15;

    @Override
    public void runOpMode() {
        MecanumDrive.Params params = MecanumDrive.PARAMS;
        if (params.kV == 0) {
            throw new RuntimeException("Not tuned yet: do step 4 first (kV in MecanumDrive is still 0).");
        }

        RampRecorder rec = new RampRecorder(hardwareMap);

        telemetry.addLine("Step 5: Lateral Ramp (finds lateralInPerTick)");
        telemetry.addLine("Needs 8 ft of clear floor to the robot's LEFT.");
        telemetry.addLine(String.format(Locale.US,
                "Press START. The robot strafes left and stops by itself after %.0f in.", STOP_AFTER_INCHES));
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
            // Strafe left: front-left and back-right backward, back-left and front-right forward.
            rec.setPowers(-power, power, -power, power);
            rec.sample(power);

            double traveled = rec.leftInches();
            telemetry.addLine(String.format(Locale.US, "Strafing left: %.0f of %.0f in", traveled, STOP_AFTER_INCHES));
            telemetry.addLine("Press B to stop early.");
            telemetry.update();

            if (traveled >= STOP_AFTER_INCHES || gamepad1.b || rec.seconds() > MAX_SECONDS) {
                break;
            }
            if (traveled < -3) {
                problem = "The sideways pod counts the wrong way, or the robot went right. Redo steps 1 and 2.";
                break;
            }
            if (rec.seconds() > 6 && traveled < 1) {
                problem = "The robot isn't strafing, or the sideways pod isn't counting. Check steps 1 and 2.";
                break;
            }
        }
        rec.stopMotors();
        if (!opModeIsActive()) return;
        if (problem != null) {
            RampRecorder.showProblem(this, telemetry, problem);
            return;
        }

        RampMath.LateralResult r = RampMath.lateralRamp(rec.array(rec.times), rec.array(rec.powers),
                rec.array(rec.voltages), rec.array(rec.perpTicks), params.inPerTick, params.kS, params.kV, MIN_SPEED);
        if (r.problem != null) {
            RampRecorder.showProblem(this, telemetry, r.problem);
            return;
        }

        telemetry.addLine("DONE. In MecanumDrive.java (Params), set:");
        telemetry.addLine(String.format(Locale.US, "    lateralInPerTick = %.7f", r.lateralInPerTick));
        telemetry.addLine();
        telemetry.addLine(RampRecorder.quality(r.fit.rSquared));
        telemetry.addLine(String.format(Locale.US,
                "Strafing gets %.0f%% of forward speed (usually 70-100%%).", r.percentOfForward));
        telemetry.addLine("Then deploy, and do step 6.");
        telemetry.update();
        RampRecorder.holdScreen(this);
    }
}
