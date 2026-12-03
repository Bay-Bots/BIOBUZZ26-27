package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.Objects;

/**
 * Road Runner localizer for the goBILDA Pinpoint odometry computer.
 *
 * This is the official Road Runner quickstart PinpointLocalizer with two team-specific changes:
 *
 *  1. It uses OUR copy of the Pinpoint driver (org.firstinspires.ftc.teamcode.GoBildaPinpointDriver).
 *     FTC SDK 10.2 (what this project is on) does not have a built-in Pinpoint driver; one was added
 *     to the SDK in 10.3. If you ever update the SDK to 10.3 or newer, see "Updating the FTC SDK" in
 *     ROADRUNNER_GUIDE.md: you must delete our driver copy and import
 *     com.qualcomm.hardware.gobilda.GoBildaPinpointDriver here instead.
 *
 *  2. The parameters below start from the values the team measured in January 2026, converted
 *     to Road Runner "tick" units. Tuning step 6 (AngularRampLogger) measures these for real -
 *     replace them with its numbers when you get there.
 *
 * Our hardware: two goBILDA 4-bar odometry pods plugged into the Pinpoint. The forward-rolling
 * (parallel) pod goes in the Pinpoint's X port, the sideways-rolling (perpendicular) pod in its Y port.
 *
 * Road Runner's axes: +x = robot forward, +y = robot LEFT, heading counter-clockwise is positive.
 */
@Config
public final class PinpointLocalizer implements Localizer {
    public static class Params {
        // Where the odometry pods are, measured from the CENTER of the robot, in encoder ticks.
        //   (ticks = millimeters * 19.894 for goBILDA 4-bar pods)
        //
        // parYTicks: how far LEFT of center the PARALLEL (forward-rolling, Pinpoint "X") pod is.
        //            Right of center is negative.
        //            Start value: -157 mm (pod 157 mm to the right of center) = -3123.4 ticks
        public double parYTicks = -3123.4;

        // perpXTicks: how far FORWARD of center the PERPENDICULAR (sideways-rolling, Pinpoint "Y") pod is.
        //             Behind center is negative.
        //             Start value: 15 mm forward of center = 298.4 ticks
        public double perpXTicks = 298.4;
    }

    public static Params PARAMS = new Params();

    public final GoBildaPinpointDriver driver;
    public final GoBildaPinpointDriver.EncoderDirection initialParDirection, initialPerpDirection;

    private Pose2d txWorldPinpoint;
    private Pose2d txPinpointRobot = new Pose2d(0, 0, 0);

    public PinpointLocalizer(HardwareMap hardwareMap, double inPerTick, Pose2d initialPose) {
        // TODO: make sure your config has a Pinpoint device with this name
        //   see https://ftc-docs.firstinspires.org/en/latest/hardware_and_software_configuration/configuring/index.html
        driver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Units are given to the Pinpoint in millimeters on purpose: the driver's inch
        // conversion for encoder resolution is wrong, but millimeters work correctly.
        double mmPerTick = inPerTick * 25.4;
        driver.setEncoderResolution(1 / mmPerTick, DistanceUnit.MM);
        driver.setOffsets(mmPerTick * PARAMS.parYTicks, mmPerTick * PARAMS.perpXTicks, DistanceUnit.MM);

        // TODO: reverse encoder directions if needed (check with tuning step 2, DeadWheelDirectionDebugger).
        //   The parallel (X) pod must count UP when the robot moves forward.
        //   The perpendicular (Y) pod must count UP when the robot moves LEFT.
        //   Start values come from the team's January 2026 Road Runner setup.
        initialParDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
        initialPerpDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;

        driver.setEncoderDirections(initialParDirection, initialPerpDirection);

        // Zeroes the position and recalibrates the Pinpoint's gyro. The robot must be still during
        // init (this happens when you press INIT, not when you press START).
        driver.resetPosAndIMU();

        txWorldPinpoint = initialPose;
    }

    @Override
    public void setPose(Pose2d pose) {
        txWorldPinpoint = pose.times(txPinpointRobot.inverse());
    }

    @Override
    public Pose2d getPose() {
        return txWorldPinpoint.times(txPinpointRobot);
    }

    @Override
    public PoseVelocity2d update() {
        driver.update();
        if (Objects.requireNonNull(driver.getDeviceStatus()) == GoBildaPinpointDriver.DeviceStatus.READY) {
            txPinpointRobot = new Pose2d(driver.getPosX(DistanceUnit.INCH), driver.getPosY(DistanceUnit.INCH), driver.getHeading(UnnormalizedAngleUnit.RADIANS));
            Vector2d worldVelocity = new Vector2d(driver.getVelX(DistanceUnit.INCH), driver.getVelY(DistanceUnit.INCH));
            Vector2d robotVelocity = Rotation2d.fromDouble(-txPinpointRobot.heading.log()).times(worldVelocity);

            return new PoseVelocity2d(robotVelocity, driver.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
        }
        return new PoseVelocity2d(new Vector2d(0, 0), 0);
    }
}
