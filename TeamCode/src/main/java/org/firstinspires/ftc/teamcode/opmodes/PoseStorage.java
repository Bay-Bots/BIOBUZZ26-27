package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.roadrunner.Pose2d;

/**
 * Hands the robot's field position and alliance from an auto to the TeleOp that runs after it.
 * This is not an OpMode.
 *
 * Static fields keep their values from one OpMode to the next while the Robot Controller app keeps
 * running. They are lost if the app restarts or the robot is turned off between the auto and the TeleOp.
 *
 * Autos: call PoseStorage.save(pose, isRed) on every loop (so it is current even if the auto is stopped
 *        early) and once more at the end.
 * TeleOp: at INIT, if PoseStorage.hasPose(maxAgeSec), start the odometry at PoseStorage.pose and default
 *         the alliance to PoseStorage.isRed.
 *
 * FIELD COORDINATES: inches from the center of the field, as in MeepMeep: +x right, +y up, heading 0
 * faces +x, counter-clockwise is positive. Heading is Road Runner's (the motorFront end).
 */
public final class PoseStorage {

    private PoseStorage() {}

    /** The last pose an auto saved, or null if no auto has run since the app started. */
    public static volatile Pose2d pose = null;
    /** The alliance of the last auto that saved a pose. */
    public static volatile boolean isRed = true;
    /** System.currentTimeMillis() when the pose was saved. */
    public static volatile long savedAtMs = 0;

    public static void save(Pose2d currentPose, boolean red) {
        if (currentPose == null) return;
        pose = currentPose;
        isRed = red;
        savedAtMs = System.currentTimeMillis();
    }

    /** True if an auto saved a pose in the last maxAgeSec seconds. */
    public static boolean hasPose(double maxAgeSec) {
        return pose != null && System.currentTimeMillis() - savedAtMs <= (long) (maxAgeSec * 1000.0);
    }

    /** Forgets the saved pose (the TeleOp can call this once it has used it). */
    public static void clear() {
        pose = null;
        savedAtMs = 0;
    }
}
