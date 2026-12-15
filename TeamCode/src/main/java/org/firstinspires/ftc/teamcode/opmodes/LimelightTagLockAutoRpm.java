// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/LimelightTagLockAutoRpm.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * Limelight Tag Lock + AUTO RPM from tag distance: the turret and the spin motor only, for testing.
 *
 * It runs TagLockAndAutoRpm, the same turret and motor code as OB TeleOp Consolidated and the autos,
 * so what you see here is what they do (how it works and all its settings: see TagLockAndAutoRpm).
 *
 * PART A - LIMELIGHT TAG LOCK (automatic, no buttons)
 *   At Init the turret goes to its start (180 degrees of turret from servo position 0). From Play it
 *   sweeps up to 180 degrees each way looking for AprilTag 30-37, turns to aim at the middle of the
 *   Cell above that row of tags, and stays locked on. Light: red = searching, yellow = aligning,
 *   green = locked, off = the Limelight is not sending data.
 *
 * PART B - AUTO RPM FROM TAG DISTANCE
 *   When you press PLAY the motor spins at 2500 RPM until the camera has measured a distance, then
 *   at the RPM from the DISTANCE -> RPM table for the distance to the middle of the row.
 *   Buttons (gamepad1):
 *     - Dpad down:       STOP (motor coasts down)
 *     - A while stopped: restart (back to automatic speed)
 *
 * Robot Configuration: Limelight 3A "limelight", turret servo "camServo", motor "spinMotor", and the
 * optional RGB light "rgbLight".
 */
@TeleOp(name = "Limelight Tag Lock + Auto RPM", group = "Test")
public class LimelightTagLockAutoRpm extends LinearOpMode {

    private static final String BUTTONS_TEXT = "Dpad down: STOP | A while stopped: restart";

    @Override
    public void runOpMode() {
        // The turret goes to its start position, and the Limelight starts
        TagLockAndAutoRpm aim = new TagLockAndAutoRpm(hardwareMap);

        // Send telemetry often so the Driver Station keeps up with the camera
        telemetry.setMsTransmissionInterval(11);

        while (opModeInInit()) {
            aim.readCameraOnly();
            telemetry.addData("Status", "Ready. Press Play to search for AprilTag 30-37");
            telemetry.addData("Limelight", aim.limelightStatus());
            telemetry.addData("Limelight sees tags", aim.tagIdsInView().isEmpty() ? "none" : aim.tagIdsInView());
            telemetry.addData("Table", aim.tableText());
            telemetry.addLine("Motor speed is automatic from tag distance (2500 RPM until a tag is seen)");
            telemetry.addLine(BUTTONS_TEXT);
            telemetry.update();
            sleep(50);
        }

        // The motor starts on Play. Don't count an A that was already held when Play was pressed.
        aim.spinOn();
        boolean prevA = gamepad1.a;

        while (opModeIsActive()) {
            boolean a = gamepad1.a;
            if (gamepad1.dpad_down) aim.spinOff();     // stop wins
            else if (a && !prevA) aim.spinOn();        // only does something while stopped
            prevA = a;

            aim.update();

            aim.addTelemetry(telemetry);
            telemetry.addLine(BUTTONS_TEXT);
            telemetry.update();
        }

        aim.stop();
    }
}
