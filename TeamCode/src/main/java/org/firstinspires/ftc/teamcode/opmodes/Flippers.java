package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * The two flipper servos, "flipperLeft" and "flipperRight", and their settings. The auto
 * (redAllianceAndWeAreBetterTeamSoYeah) and OB TeleOp Consolidated (X flips them up and down) both use this
 * class, so the positions are set once, here.
 *   flip UP:   both servos at their UP (init) positions.
 *   flip DOWN: both FLIP_DOWN_DEG (90) down from their UP positions.
 * A flipper that isn't in the Robot Configuration is skipped, so the OpModes still run without it.
 */
public class Flippers {

    public enum Flip { UP, DOWN }

    // Names in the Robot Configuration
    public static final String LEFT_NAME  = "flipperLeft";
    public static final String RIGHT_NAME = "flipperRight";

    // Each servo's position (0 to 1) with its flipper UP. PLACEHOLDERS: find them on the robot first.
    public static final double FLIPPER_LEFT_UP_POS  = 0.5;
    public static final double FLIPPER_RIGHT_UP_POS = 0.5;
    // Which way each servo turns to go DOWN: -1 = toward lower positions, +1 = toward higher ones.
    // If a flipper goes up instead of down, change its sign. (Two servos that face each other turn
    // opposite ways: then one is -1 and the other +1.)
    public static final int FLIPPER_LEFT_DOWN_WAY  = -1;
    public static final int FLIPPER_RIGHT_DOWN_WAY = -1;
    // How many degrees the servo turns from position 0 to 1: goBILDA 2000 Series Dual Mode Servo 300,
    // REV Smart Robot Servo 270, Axon whatever it's programmed to (often 180 or 355).
    public static final double FLIPPER_SERVO_RANGE_DEG = 300.0;
    public static final double FLIP_DOWN_DEG = 90.0;

    private final Servo flipperLeft, flipperRight;   // null if not in the Robot Configuration
    private Flip flip = Flip.UP;                     // the last flip set

    /** Finds the two servos. It doesn't move them: setFlip(Flip.UP) does that. */
    public Flippers(HardwareMap hardwareMap) {
        flipperLeft = hardwareMap.tryGet(Servo.class, LEFT_NAME);
        flipperRight = hardwareMap.tryGet(Servo.class, RIGHT_NAME);
    }

    /**
     * Sets the flippers: UP = both servos at their UP (init) positions, DOWN = both FLIP_DOWN_DEG (90)
     * down from there. A flipper that isn't in the Robot Configuration is skipped.
     */
    public void setFlip(Flip newFlip) {
        flip = newFlip;
        double down = FLIP_DOWN_DEG / FLIPPER_SERVO_RANGE_DEG;   // 90 degrees, as a change in servo position
        if (flipperLeft != null) {
            flipperLeft.setPosition(flip == Flip.UP ? FLIPPER_LEFT_UP_POS
                    : Range.clip(FLIPPER_LEFT_UP_POS + FLIPPER_LEFT_DOWN_WAY * down, 0.0, 1.0));
        }
        if (flipperRight != null) {
            flipperRight.setPosition(flip == Flip.UP ? FLIPPER_RIGHT_UP_POS
                    : Range.clip(FLIPPER_RIGHT_UP_POS + FLIPPER_RIGHT_DOWN_WAY * down, 0.0, 1.0));
        }
    }

    /** The last flip set. */
    public Flip getFlip() {
        return flip;
    }

    /** False if "flipperLeft" or "flipperRight" is missing from the Robot Configuration. */
    public boolean bothConfigured() {
        return flipperLeft != null && flipperRight != null;
    }
}
