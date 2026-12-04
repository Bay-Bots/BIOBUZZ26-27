package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Locale;

/**
 * Tuning step 6 (Angular Ramp): finds trackWidthTicks and the two pod positions, and shows them
 * on the Driver Hub.
 *
 * The robot spins LEFT in place with slowly rising power for STOP_AFTER_SECONDS (or until you
 * press B). Needs kS and kV from step 4. This replaces Road Runner's AngularRampLogger and its
 * dead-wheel-angular-ramp web page (see RampMath.angularRamp for the two differences).
 */
public final class AngularRampTuner extends LinearOpMode {
    public static double POWER_PER_SEC = 0.1;
    public static double STOP_AFTER_SECONDS = 6;
    /** Samples turning slower than this (rad/s) are left out. */
    public static double MIN_TURN_RATE = 0.5;

    @Override
    public void runOpMode() {
        MecanumDrive.Params params = MecanumDrive.PARAMS;
        if (params.kV == 0) {
            throw new RuntimeException("Not tuned yet: do step 4 first (kV in MecanumDrive is still 0).");
        }

        RampRecorder rec = new RampRecorder(hardwareMap);

        telemetry.addLine("Step 6: Angular Ramp (finds track width and pod positions)");
        telemetry.addLine("Clear 3 ft all around the robot.");
        telemetry.addLine(String.format(Locale.US,
                "Press START. The robot spins left, faster and faster, for %.0f seconds.", STOP_AFTER_SECONDS));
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
        double fastestTurn = 0;
        rec.startClock();
        while (opModeIsActive()) {
            double power = POWER_PER_SEC * rec.seconds();
            // Spin left: left wheels backward, right wheels forward.
            rec.setPowers(-power, -power, power, power);
            rec.sample(power);
            fastestTurn = Math.max(fastestTurn, rec.turnRate());

            telemetry.addLine(String.format(Locale.US, "Spinning: %.0f of %.0f seconds",
                    rec.seconds(), STOP_AFTER_SECONDS));
            telemetry.addLine("Press B to stop early.");
            telemetry.update();

            if (rec.seconds() >= STOP_AFTER_SECONDS || gamepad1.b) {
                break;
            }
            if (rec.turnRate() < -1) {
                problem = "The Pinpoint says the robot is turning RIGHT. Check that the Pinpoint is label-up "
                        + "(step 2b heading check) and the motor directions (step 1).";
                break;
            }
            if (rec.seconds() > 3 && fastestTurn < 0.2) {
                problem = "The robot isn't turning, or the Pinpoint isn't reading. Check step 1 and the Pinpoint cable.";
                break;
            }
        }
        rec.stopMotors();
        if (!opModeIsActive()) return;
        if (problem != null) {
            RampRecorder.showProblem(this, telemetry, problem);
            return;
        }

        RampMath.AngularResult r = RampMath.angularRamp(rec.array(rec.times), rec.array(rec.powers),
                rec.array(rec.voltages), rec.array(rec.parTicks), rec.array(rec.perpTicks),
                rec.array(rec.turnRates), params.kS, params.kV, MIN_TURN_RATE);
        if (r.problem != null) {
            RampRecorder.showProblem(this, telemetry, r.problem);
            return;
        }

        double mmPerTick = params.inPerTick * 25.4;
        telemetry.addLine("DONE. In MecanumDrive.java (Params), set:");
        telemetry.addLine(String.format(Locale.US, "    trackWidthTicks = %.1f", r.trackWidthTicks));
        telemetry.addLine("In PinpointLocalizer.java (Params), set:");
        telemetry.addLine(String.format(Locale.US, "    parYTicks = %.1f", r.parYTicks));
        telemetry.addLine(String.format(Locale.US, "    perpXTicks = %.1f", r.perpXTicks));
        telemetry.addLine();
        telemetry.addLine(String.format(Locale.US,
                "Check: track width = %.1f in (about the distance between the left and right wheels).",
                r.trackWidthTicks * params.inPerTick));
        telemetry.addLine(String.format(Locale.US, "Forward pod: %.0f mm %s of center. Sideways pod: %.0f mm %s.",
                Math.abs(r.parYTicks * mmPerTick), r.parYTicks >= 0 ? "LEFT" : "RIGHT",
                Math.abs(r.perpXTicks * mmPerTick), r.perpXTicks >= 0 ? "in FRONT of center" : "BEHIND center"));
        telemetry.addLine(RampRecorder.quality(r.trackWidthFit.rSquared));
        telemetry.addLine("Then deploy, and do the 2b spin check.");
        telemetry.update();
        RampRecorder.holdScreen(this);
    }
}
