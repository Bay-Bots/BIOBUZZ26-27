package org.firstinspires.ftc.teamcode.tuning;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.reflection.ReflectionConfig;
import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.AngularRampLogger;
import com.acmerobotics.roadrunner.ftc.DeadWheelDirectionDebugger;
import com.acmerobotics.roadrunner.ftc.DriveType;
import com.acmerobotics.roadrunner.ftc.DriveView;
import com.acmerobotics.roadrunner.ftc.DriveViewFactory;
import com.acmerobotics.roadrunner.ftc.EncoderGroup;
import com.acmerobotics.roadrunner.ftc.EncoderRef;
import com.acmerobotics.roadrunner.ftc.ForwardPushTest;
import com.acmerobotics.roadrunner.ftc.ForwardRampLogger;
import com.acmerobotics.roadrunner.ftc.LateralRampLogger;
import com.acmerobotics.roadrunner.ftc.ManualFeedforwardTuner;
import com.acmerobotics.roadrunner.ftc.MecanumMotorDirectionDebugger;
import com.acmerobotics.roadrunner.ftc.PinpointEncoderGroup;
import com.acmerobotics.roadrunner.ftc.PinpointIMU;
import com.acmerobotics.roadrunner.ftc.PinpointView;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
// Our own copy of the Pinpoint driver (FTC SDK 10.2 has no built-in one). If you update the SDK to
// 10.3+, switch this to com.qualcomm.hardware.gobilda.GoBildaPinpointDriver - see ROADRUNNER_GUIDE.md.
import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Road Runner tuning op modes, set up for OUR robot only:
 *   mecanum drive + goBILDA Pinpoint Odometry Computer + two goBILDA 4-bar odometry pods
 *   (forward-rolling pod in the Pinpoint's X port, sideways-rolling pod in its Y port).
 * All position tracking comes from the Pinpoint; no other odometry hardware is supported here.
 *
 * On the Driver Station they're in the TeleOp list, group "RR Tuning", numbered in the order you run
 * them. The numbers match the steps in ROADRUNNER_GUIDE.md.
 * ("Dead wheels" in the tuners' messages means our odometry pods.)
 */
public final class TuningOpModes {
    public static final String GROUP = "RR Tuning";

    // Set to true to hide all the tuning op modes (for example at competition).
    public static final boolean DISABLED = false;

    private TuningOpModes() {}

    private static OpModeMeta meta(String name) {
        return new OpModeMeta.Builder()
                .setName(name)
                .setGroup(GROUP)
                .setFlavor(OpModeMeta.Flavor.TELEOP)
                .build();
    }

    /** Lets the tuners read the two pods and flip their directions through the Pinpoint. */
    private static PinpointView makePinpointView(PinpointLocalizer pl) {
        return new PinpointView() {
            GoBildaPinpointDriver.EncoderDirection parDirection = pl.initialParDirection;
            GoBildaPinpointDriver.EncoderDirection perpDirection = pl.initialPerpDirection;

            @Override
            public void update() {
                pl.driver.update();
            }

            @Override
            public int getParEncoderPosition() {
                return pl.driver.getEncoderX();
            }

            @Override
            public int getPerpEncoderPosition() {
                return pl.driver.getEncoderY();
            }

            @Override
            public float getHeadingVelocity(UnnormalizedAngleUnit unit) {
                return (float) pl.driver.getHeadingVelocity(unit);
            }

            @Override
            public void setParDirection(@NonNull DcMotorSimple.Direction direction) {
                parDirection = direction == DcMotorSimple.Direction.FORWARD ?
                        GoBildaPinpointDriver.EncoderDirection.FORWARD :
                        GoBildaPinpointDriver.EncoderDirection.REVERSED;
                pl.driver.setEncoderDirections(parDirection, perpDirection);
            }

            @Override
            public DcMotorSimple.Direction getParDirection() {
                return parDirection == GoBildaPinpointDriver.EncoderDirection.FORWARD ?
                        DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE;
            }

            @Override
            public void setPerpDirection(@NonNull DcMotorSimple.Direction direction) {
                perpDirection = direction == DcMotorSimple.Direction.FORWARD ?
                        GoBildaPinpointDriver.EncoderDirection.FORWARD :
                        GoBildaPinpointDriver.EncoderDirection.REVERSED;
                pl.driver.setEncoderDirections(parDirection, perpDirection);
            }

            @Override
            public DcMotorSimple.Direction getPerpDirection() {
                return perpDirection == GoBildaPinpointDriver.EncoderDirection.FORWARD ?
                        DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE;
            }
        };
    }

    /**
     * What the tuners see of our robot: the four mecanum motors, and the Pinpoint's two pods and gyro.
     * The drive motors' own encoders aren't used; all position tracking comes from the Pinpoint.
     */
    private static DriveView makeDriveView(HardwareMap hardwareMap) {
        MecanumDrive md = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        if (!(md.localizer instanceof PinpointLocalizer)) {
            throw new IllegalStateException("These tuning op modes are set up for the goBILDA Pinpoint only.");
        }
        PinpointView pv = makePinpointView((PinpointLocalizer) md.localizer);

        List<EncoderGroup> encoderGroups = Collections.singletonList(new PinpointEncoderGroup(pv));
        List<EncoderRef> noDriveEncoders = Collections.emptyList();
        List<EncoderRef> parallelPod = Collections.singletonList(new EncoderRef(0, 0));      // Pinpoint X port
        List<EncoderRef> perpendicularPod = Collections.singletonList(new EncoderRef(0, 1)); // Pinpoint Y port

        return new DriveView(
                DriveType.MECANUM,
                MecanumDrive.PARAMS.inPerTick,
                MecanumDrive.PARAMS.maxWheelVel,
                MecanumDrive.PARAMS.minProfileAccel,
                MecanumDrive.PARAMS.maxProfileAccel,
                encoderGroups,
                Arrays.asList(md.leftFront, md.leftBack),
                Arrays.asList(md.rightFront, md.rightBack),
                noDriveEncoders,
                noDriveEncoders,
                parallelPod,
                perpendicularPod,
                new PinpointIMU(pv), // heading comes from the Pinpoint's own gyro
                md.voltageSensor,
                () -> new MotorFeedforward(MecanumDrive.PARAMS.kS,
                        MecanumDrive.PARAMS.kV / MecanumDrive.PARAMS.inPerTick,
                        MecanumDrive.PARAMS.kA / MecanumDrive.PARAMS.inPerTick),
                0
        );
    }

    @OpModeRegistrar
    public static void register(OpModeManager manager) {
        if (DISABLED) return;

        DriveViewFactory dvf = TuningOpModes::makeDriveView;

        // In tuning order. The numbers match the steps in ROADRUNNER_GUIDE.md.
        manager.register(meta("1 MecanumMotorDirectionDebugger"), new MecanumMotorDirectionDebugger(dvf));
        manager.register(meta("2 DeadWheelDirectionDebugger"), new DeadWheelDirectionDebugger(dvf));
        manager.register(meta("2b LocalizationTest"), LocalizationTest.class);
        manager.register(meta("3 ForwardPushTest"), new ForwardPushTest(dvf));
        manager.register(meta("4 ForwardRampLogger"), new ForwardRampLogger(dvf));
        manager.register(meta("5 LateralRampLogger"), new LateralRampLogger(dvf));
        manager.register(meta("6 AngularRampLogger"), new AngularRampLogger(dvf));
        manager.register(meta("7 ManualFeedforwardTuner"), new ManualFeedforwardTuner(dvf));
        manager.register(meta("8 ManualFeedbackTuner"), ManualFeedbackTuner.class);
        manager.register(meta("9 SplineTest"), SplineTest.class);

        // Tuner settings you can change in FTC Dashboard (ramp speed, test distance, ...).
        FtcDashboard.getInstance().withConfigRoot(configRoot -> {
            for (Class<?> c : Arrays.asList(
                    AngularRampLogger.class,
                    ForwardRampLogger.class,
                    LateralRampLogger.class,
                    ManualFeedforwardTuner.class,
                    MecanumMotorDirectionDebugger.class,
                    ManualFeedbackTuner.class
            )) {
                configRoot.putVariable(c.getSimpleName(), ReflectionConfig.createVariableFromClass(c));
            }
        });
    }
}
