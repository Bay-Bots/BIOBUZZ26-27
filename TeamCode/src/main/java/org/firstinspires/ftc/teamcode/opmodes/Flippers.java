package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.IOException;
import java.util.Arrays;
import java.util.Locale;

/**
 * The two flipper servos, "flipperLeft" and "flipperRight", and their positions. Every program that moves
 * the flippers uses this class (OB TeleOp Consolidated, where X flips them up and down, the shooting autos,
 * the Limelight-broken autos and the park autos), so the positions are set once, here, for all of them.
 *
 * THE FOUR POSITIONS: each servo has an UP position and a DOWN position (0 to 1).
 *   flip UP:   both servos at their UP positions (every program puts them there at INIT).
 *   flip DOWN: both servos at their DOWN positions.
 * Find and save them on the robot with the "Flipper Position Setup" TeleOp. It saves them on the Control
 * Hub (FIRST/settings/flipper_positions.txt) and every program reads that file at INIT, so once the four
 * positions are saved, all the programs use them. No code change, and deploying new code keeps the file.
 *
 * A position that isn't saved yet uses its default below: UP = FLIPPER_*_UP_POS, DOWN = FLIP_DOWN_DEG (90)
 * from that flipper's UP position. The programs' INIT screens warn while any of the four isn't saved.
 * A flipper that isn't in the Robot Configuration is skipped, so the OpModes still run without it.
 */
public class Flippers {

    public enum Flip { UP, DOWN }

    /** Which flipper */
    public enum Side { LEFT, RIGHT }

    // Names in the Robot Configuration
    public static final String LEFT_NAME  = "flipperLeft";
    public static final String RIGHT_NAME = "flipperRight";

    /** The file the positions are saved in, on the Control Hub: /sdcard/FIRST/settings/flipper_positions.txt */
    public static final String FILE_NAME = "flipper_positions.txt";

    // ---- DEFAULTS: only used for a position that hasn't been saved with Flipper Position Setup ----
    // Each servo's position (0 to 1) with its flipper UP.
    public static final double FLIPPER_LEFT_UP_POS  = 0.5;
    public static final double FLIPPER_RIGHT_UP_POS = 0.5;
    // Which way each servo turns to go DOWN: -1 = toward lower positions, +1 = toward higher ones.
    // (Two servos that face each other turn opposite ways: then one is -1 and the other +1.)
    // Flipper Position Setup also uses it so that pushing a stick up moves that flipper toward UP, until
    // that flipper's UP and DOWN are both saved (from then on it goes by those).
    public static final int FLIPPER_LEFT_DOWN_WAY  = -1;
    public static final int FLIPPER_RIGHT_DOWN_WAY = -1;
    // How many degrees the servo turns from position 0 to 1: goBILDA 2000 Series Dual Mode Servo 300,
    // REV Smart Robot Servo 270, Axon whatever it's programmed to (often 180 or 355).
    public static final double FLIPPER_SERVO_RANGE_DEG = 300.0;
    public static final double FLIP_DOWN_DEG = 90.0;

    // The names of the four positions in the file, [side][flip]
    private static final String[][] KEYS = { { "left_up", "left_down" }, { "right_up", "right_down" } };

    private final Servo flipperLeft, flipperRight;   // null if not in the Robot Configuration
    // The saved positions, [side][flip], read from the file when this is made. NaN = not saved.
    private final double[][] saved = { { Double.NaN, Double.NaN }, { Double.NaN, Double.NaN } };
    private String readProblem = "";                 // why the file couldn't be read, or ""
    private Flip flip = Flip.UP;                     // the last flip set

    /** Finds the two servos and reads the saved positions. It doesn't move them: setFlip(Flip.UP) does that. */
    public Flippers(HardwareMap hardwareMap) {
        flipperLeft = hardwareMap.tryGet(Servo.class, LEFT_NAME);
        flipperRight = hardwareMap.tryGet(Servo.class, RIGHT_NAME);
        readSaved();
    }

    /**
     * Sets the flippers: UP = both servos at their UP positions, DOWN = both at their DOWN positions (the
     * saved ones, or the defaults for any not saved). A flipper that isn't in the Robot Configuration is skipped.
     */
    public void setFlip(Flip newFlip) {
        flip = newFlip;
        moveTo(Side.LEFT, position(Side.LEFT, flip));
        moveTo(Side.RIGHT, position(Side.RIGHT, flip));
    }

    /** The last flip set. */
    public Flip getFlip() {
        return flip;
    }

    /** False if "flipperLeft" or "flipperRight" is missing from the Robot Configuration. */
    public boolean bothConfigured() {
        return flipperLeft != null && flipperRight != null;
    }

    /** False if this flipper's servo is missing from the Robot Configuration. */
    public boolean isConfigured(Side side) {
        return servo(side) != null;
    }

    /**
     * Moves one servo to a position (0 to 1) without changing getFlip(). Skipped if it isn't in the Robot
     * Configuration. For Flipper Position Setup: the other programs use setFlip().
     */
    public void moveTo(Side side, double position) {
        Servo servo = servo(side);
        if (servo != null) servo.setPosition(Range.clip(position, 0.0, 1.0));
    }

    /** Where a servo goes for a flip: its saved position, or the default if that one isn't saved. */
    public double position(Side side, Flip forFlip) {
        double savedPosition = saved[side.ordinal()][forFlip.ordinal()];
        if (!Double.isNaN(savedPosition)) return savedPosition;
        if (forFlip == Flip.UP) return side == Side.LEFT ? FLIPPER_LEFT_UP_POS : FLIPPER_RIGHT_UP_POS;
        // DOWN not saved: FLIP_DOWN_DEG (90) from the UP position, the way FLIPPER_*_DOWN_WAY says
        return Range.clip(position(side, Flip.UP) + downWay(side) * FLIP_DOWN_DEG / FLIPPER_SERVO_RANGE_DEG,
                0.0, 1.0);
    }

    /** True if this position is saved (false: it uses the default from this file). */
    public boolean isSaved(Side side, Flip forFlip) {
        return !Double.isNaN(saved[side.ordinal()][forFlip.ordinal()]);
    }

    /** How many of the four positions are saved (0 to 4). */
    public int savedCount() {
        int count = 0;
        for (Side side : Side.values()) {
            for (Flip f : Flip.values()) {
                if (isSaved(side, f)) count++;
            }
        }
        return count;
    }

    /** True if all four positions are saved. */
    public boolean allSaved() {
        return savedCount() == 4;
    }

    /** For the INIT screens: "" if all four positions are saved, otherwise a one-line warning. */
    public String notSavedWarning() {
        if (!readProblem.isEmpty()) return "!! Can't read the saved flipper positions: run Flipper Position Setup";
        int notSaved = 4 - savedCount();
        if (notSaved == 0) return "";
        return "!! " + (notSaved == 4 ? "The" : notSaved + " of the 4")
                + " flipper positions aren't saved: run Flipper Position Setup";
    }

    /** Why the file of saved positions couldn't be read, or "" (no file yet is not a problem). */
    public String readProblem() {
        return readProblem;
    }

    /**
     * Saves a servo's position for a flip in the file on the Control Hub (the other saved positions stay
     * as they are) and uses it from now on. Every program reads the file at INIT. The file keeps 4 decimals.
     */
    public void save(Side side, Flip forFlip, double position) throws IOException {
        if (!(position >= 0.0 && position <= 1.0)) {
            throw new IllegalArgumentException("a servo position is 0 to 1, not " + position);
        }
        double rounded = Math.round(position * 10000.0) / 10000.0;
        double[][] next = { saved[0].clone(), saved[1].clone() };
        next[side.ordinal()][forFlip.ordinal()] = rounded;
        write(next);
        saved[side.ordinal()][forFlip.ordinal()] = rounded;   // only once it is in the file
    }

    /**
     * Forgets all four saved positions: deletes the file, so every program goes back to the defaults in this
     * file from its next INIT. For Flipper Position Setup's reset (hold B).
     */
    public void clearSaved() throws IOException {
        File file = file();
        //noinspection ResultOfMethodCallIgnored
        new File(file.getPath() + ".tmp").delete();
        if (file.exists() && !file.delete()) throw new IOException("couldn't delete " + file.getPath());
        for (double[] row : saved) Arrays.fill(row, Double.NaN);
        readProblem = "";
    }

    /** -1 if this servo turns toward lower positions to go DOWN, +1 if higher (FLIPPER_*_DOWN_WAY). */
    public static int downWay(Side side) {
        return side == Side.LEFT ? FLIPPER_LEFT_DOWN_WAY : FLIPPER_RIGHT_DOWN_WAY;
    }

    /** The file on the Control Hub: /sdcard/FIRST/settings/flipper_positions.txt */
    public static File file() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    private Servo servo(Side side) {
        return side == Side.LEFT ? flipperLeft : flipperRight;
    }

    /**
     * Reads the saved positions from the file: one "name=position" per line, for example "left_up=0.5120".
     * It never stops the program: with no file, or a file it can't read, the defaults are used.
     */
    private void readSaved() {
        try {
            File file = file();
            if (!file.exists()) return;   // nothing saved yet
            for (String line : ReadWriteFile.readFileOrThrow(file).split("\\r?\\n")) {
                int equals = line.indexOf('=');
                if (equals < 0 || line.trim().startsWith("#")) continue;
                String key = line.substring(0, equals).trim();
                double value;
                try {
                    value = Double.parseDouble(line.substring(equals + 1).trim());
                } catch (NumberFormatException e) {
                    continue;   // not a number: skip the line
                }
                if (!(value >= 0.0 && value <= 1.0)) continue;   // not a servo position
                for (Side side : Side.values()) {
                    for (Flip f : Flip.values()) {
                        if (key.equals(KEYS[side.ordinal()][f.ordinal()])) saved[side.ordinal()][f.ordinal()] = value;
                    }
                }
            }
        } catch (Exception e) {
            for (double[] row : saved) Arrays.fill(row, Double.NaN);
            readProblem = e.getMessage() != null ? e.getMessage() : e.toString();
        }
    }

    /** Writes the positions (NaN = not saved) to the file, in place of what was there. */
    private static void write(double[][] positions) throws IOException {
        StringBuilder text = new StringBuilder();
        text.append("# Flipper servo positions (0 to 1), saved by the Flipper Position Setup TeleOp.\n");
        text.append("# Every program that moves the flippers reads this file at INIT (see Flippers.java).\n");
        for (Side side : Side.values()) {
            for (Flip f : Flip.values()) {
                double p = positions[side.ordinal()][f.ordinal()];
                if (!Double.isNaN(p)) {
                    text.append(String.format(Locale.US, "%s=%.4f\n", KEYS[side.ordinal()][f.ordinal()], p));
                }
            }
        }
        // First into a temporary file (writeFileOrThrow returns once it is on the storage), then renamed over
        // the old file in one step, so turning the robot off during a save can't leave a half-written file.
        File file = file();
        File temp = new File(file.getPath() + ".tmp");
        ReadWriteFile.writeFileOrThrow(temp, text.toString());
        if (!temp.renameTo(file)) {
            // This storage wouldn't rename it over the old file: write the file itself instead
            ReadWriteFile.writeFileOrThrow(file, text.toString());
            //noinspection ResultOfMethodCallIgnored
            temp.delete();
        }
    }
}
