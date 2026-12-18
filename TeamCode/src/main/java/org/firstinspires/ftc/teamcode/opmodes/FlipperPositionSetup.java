package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.opmodes.Flippers.Flip;
import org.firstinspires.ftc.teamcode.opmodes.Flippers.Side;

import java.util.ArrayDeque;
import java.util.Locale;

/**
 * FLIPPER POSITION SETUP: move each flipper servo and save where it is UP and where it is DOWN.
 * The four positions are saved on the Control Hub (see Flippers.java), and every program that moves the
 * flippers (OB TeleOp Consolidated and all the autos) uses them from its next INIT. No code change, no deploy.
 *
 * CONTROLS (either gamepad)
 *   Left stick up/down, or D-pad up/down   move the LEFT flipper (D-pad: slow, for fine moves)
 *   Right stick up/down                    move the RIGHT flipper
 *   Pushing up makes the servo number go up. Watch the flipper and push whichever way it needs.
 *
 *   X  save the LEFT flipper as UP          A  save the LEFT flipper as DOWN
 *   Y  save the RIGHT flipper as UP         B  save the RIGHT flipper as DOWN
 *
 *   LB  both flippers to their UP positions     RB  both flippers to their DOWN positions (to test)
 *   Hold BACK, or both triggers, for 1.5 s: RESET EVERYTHING. All 4 saved positions are erased (every
 *   program goes back to the defaults in Flippers.java) and the flippers go back to the default UP.
 *
 * HOW TO
 *   1. INIT, then PLAY. At PLAY both flippers go to their UP position (the saved one, or the default),
 *      the same as every program does at INIT. From then on the program always knows where they are.
 *   2. Follow the top line of the Driver Hub: LEFT UP (X), LEFT DOWN (A), RIGHT UP (Y), RIGHT DOWN (B).
 *   3. Press LB and RB to watch both flippers go UP and DOWN the way the TeleOp and the autos will move them.
 * Every save goes into the file right away.
 *
 * IF SOMETHING DOESN'T WORK: the Driver Hub shows the version (check the robot has this code), an event log
 * of every press and what it did (also in the robot log, tag "FlipperSetup"), and what each gamepad sends.
 * If a press isn't in the event log and doesn't show on the "Gamepad" lines, the program never got it.
 * Only the sticks, the D-pad and LB / RB change the number that gets saved: moving a flipper by hand
 * doesn't, because a servo can't tell the program where it is.
 */
@TeleOp(name = "Flipper Position Setup", group = "OB")
public class FlipperPositionSetup extends LinearOpMode {

    /** Shown on the Driver Hub, so you can check the robot is running this version. */
    public static final String VERSION = "v3: X Y A B save";

    private static final double STICK_SPEED_PER_SEC = 0.25;   // stick all the way: 75 deg a second (300-deg servo)
    private static final double DPAD_SPEED_PER_SEC = 0.05;    // D-pad held: 15 degrees a second
    private static final double STICK_DEADBAND = 0.05;
    private static final double SAME_WARNING = 0.02;          // UP and DOWN closer than this (6 deg) get a warning
    private static final double RESET_HOLD_SEC = 1.5;
    private static final int EVENTS_SHOWN = 4;
    private static final String LOG_TAG = "FlipperSetup";

    private Flippers flippers;
    // Where each servo was sent, [side]. NaN until PLAY sends both to UP.
    private final double[] position = { Double.NaN, Double.NaN };
    private final boolean[] moving = new boolean[2];               // [side]: for the event log
    private final boolean[][] savedThisRun = new boolean[2][2];    // [side][flip]: the top line goes by these
    private String last = "nothing yet";                           // what the last button did
    private final ArrayDeque<String> events = new ArrayDeque<>();  // newest first

    private final Edge xButton = new Edge(), aButton = new Edge(), yButton = new Edge(), bButton = new Edge();
    private final Edge leftBumper = new Edge(), rightBumper = new Edge();
    private double resetHeldSince = Double.NaN;
    private boolean resetDone = true;   // true: let go first (so a reset held at PLAY doesn't count)

    /** "Just pressed" for a button. Starts as held, so a button already held at PLAY doesn't count. */
    private static final class Edge {
        private boolean last = true;
        boolean pressed(boolean now) {
            boolean pressed = now && !last;
            last = now;
            return pressed;
        }
    }

    @Override
    public void runOpMode() {
        flippers = new Flippers(hardwareMap);   // also reads the positions saved before
        telemetry.setMsTransmissionInterval(100);
        event("INIT " + VERSION + " | " + flippers.savedCount() + " of 4 positions saved before");

        while (opModeInInit()) {
            telemetry.addLine("FLIPPER POSITION SETUP " + VERSION);
            telemetry.addLine(">> Press PLAY. Both flippers then go to their UP position.");
            addScreen();
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;

        safely(() -> startOver("PLAY"));
        double lastSec = getRuntime();
        while (opModeIsActive()) {
            double now = getRuntime();
            double dt = Math.min(now - lastSec, 0.1);
            lastSec = now;
            safely(() -> loopOnce(now, dt));

            telemetry.addLine("FLIPPER POSITION SETUP " + VERSION);
            telemetry.addLine(">> " + nextStep());
            telemetry.addData("Last", last);
            addScreen();
            telemetry.update();
            sleep(20);
        }
    }

    /** One pass: read both gamepads once, then move, save, test and reset. */
    private void loopOnce(double now, double dt) {
        double leftStick = stickUp(gamepad1.left_stick_y, gamepad2.left_stick_y);
        double rightStick = stickUp(gamepad1.right_stick_y, gamepad2.right_stick_y);
        boolean dpadUp = gamepad1.dpad_up || gamepad2.dpad_up;
        boolean dpadDown = gamepad1.dpad_down || gamepad2.dpad_down;
        boolean x = gamepad1.x || gamepad2.x;
        boolean a = gamepad1.a || gamepad2.a;
        boolean y = gamepad1.y || gamepad2.y;
        boolean b = gamepad1.b || gamepad2.b;
        boolean lb = gamepad1.left_bumper || gamepad2.left_bumper;
        boolean rb = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean reset = gamepad1.back || gamepad2.back
                || (gamepad1.left_trigger > 0.5 && gamepad1.right_trigger > 0.5)
                || (gamepad2.left_trigger > 0.5 && gamepad2.right_trigger > 0.5);

        // MOVE
        double leftSpeed = stickSpeed(leftStick) + (dpadUp ? DPAD_SPEED_PER_SEC : 0.0)
                - (dpadDown ? DPAD_SPEED_PER_SEC : 0.0);
        move(Side.LEFT, leftSpeed, dt);
        move(Side.RIGHT, stickSpeed(rightStick), dt);

        // SAVE
        if (xButton.pressed(x)) {
            event("X pressed" + from(gamepad1.x));
            save(Side.LEFT, Flip.UP);
        }
        if (aButton.pressed(a)) {
            event("A pressed" + from(gamepad1.a));
            save(Side.LEFT, Flip.DOWN);
        }
        if (yButton.pressed(y)) {
            event("Y pressed" + from(gamepad1.y));
            save(Side.RIGHT, Flip.UP);
        }
        if (bButton.pressed(b)) {
            event("B pressed" + from(gamepad1.b));
            save(Side.RIGHT, Flip.DOWN);
        }

        // TEST
        if (leftBumper.pressed(lb)) {
            event("LB pressed" + from(gamepad1.left_bumper));
            goTo(Flip.UP);
        }
        if (rightBumper.pressed(rb)) {
            event("RB pressed" + from(gamepad1.right_bumper));
            goTo(Flip.DOWN);
        }

        // RESET
        updateReset(reset, now);
    }

    /** Both flippers to their UP position, and nothing saved yet in this run. At PLAY and after a reset. */
    private void startOver(String why) {
        for (Side side : Side.values()) {
            position[side.ordinal()] = flippers.position(side, Flip.UP);
            savedThisRun[side.ordinal()][0] = false;
            savedThisRun[side.ordinal()][1] = false;
        }
        flippers.setFlip(Flip.UP);
        event(String.format(Locale.US, "%s: both flippers to UP (LEFT %.3f, RIGHT %.3f)", why,
                position[0], position[1]));
    }

    /** Moves a flipper at a speed (servo position per second, + = higher number). */
    private void move(Side side, double speed, double dt) {
        int i = side.ordinal();
        boolean now = speed != 0.0;
        if (now != moving[i]) {
            moving[i] = now;
            if (!flippers.isConfigured(side)) {
                if (now) event(side + " control pushed, but there is no \"" + configName(side) + "\" servo");
            } else if (now) {
                event(side + " flipper moving, number going " + (speed > 0 ? "up" : "down"));
            } else {
                event(String.format(Locale.US, "%s flipper stopped at %.3f", side, position[i]));
            }
        }
        if (!now || !flippers.isConfigured(side)) return;
        position[i] = Range.clip(position[i] + speed * dt, 0.0, 1.0);
        flippers.moveTo(side, position[i]);
    }

    /** Saves where a flipper is now as its UP or DOWN position. */
    private void save(Side side, Flip flip) {
        int i = side.ordinal();
        if (!flippers.isConfigured(side)) {
            report("NOT SAVED: no \"" + configName(side) + "\" servo in the Robot Configuration");
            return;
        }
        try {
            flippers.save(side, flip, position[i]);
            savedThisRun[i][flip.ordinal()] = true;
            position[i] = flippers.position(side, flip);   // exactly what the file keeps (4 decimals)
            flippers.moveTo(side, position[i]);
            String text = String.format(Locale.US, "SAVED %s %s = %.3f", side, flip, position[i]);
            Flip other = flip == Flip.UP ? Flip.DOWN : Flip.UP;
            if (flippers.isSaved(side, other)
                    && Math.abs(position[i] - flippers.position(side, other)) < SAME_WARNING) {
                // Only a warning: saving is never refused (a refusal is what made buttons "do nothing" before)
                text += " !! the same as its " + other + ": move the flipper, then save again";
            }
            report(text);
        } catch (Exception e) {
            report("!! COULDN'T SAVE " + side + " " + flip + ": " + e.getMessage());
        }
    }

    /** LB / RB: both flippers to their UP or DOWN positions, the way the other programs move them. */
    private void goTo(Flip flip) {
        flippers.setFlip(flip);
        StringBuilder text = new StringBuilder("both flippers to " + flip + ":");
        for (Side side : Side.values()) {
            if (!flippers.isConfigured(side)) continue;
            position[side.ordinal()] = flippers.position(side, flip);
            text.append(String.format(Locale.US, " %s %.3f%s", side, position[side.ordinal()],
                    flippers.isSaved(side, flip) ? "" : " (default)"));
        }
        report(text.toString());
    }

    /** Hold BACK (or both triggers) for RESET_HOLD_SEC: erase all four saved positions and start over. */
    private void updateReset(boolean held, double now) {
        if (!held) {
            resetHeldSince = Double.NaN;
            resetDone = false;
            return;
        }
        if (resetDone) return;
        if (Double.isNaN(resetHeldSince)) {
            resetHeldSince = now;
            event("RESET held: keep holding " + RESET_HOLD_SEC + " s");
        }
        double left = RESET_HOLD_SEC - (now - resetHeldSince);
        if (left > 0.0) {
            last = String.format(Locale.US, "Keep holding to RESET EVERYTHING: %.1f s", left);
            return;
        }
        resetDone = true;
        try {
            flippers.clearSaved();
            startOver("RESET");
            report("RESET EVERYTHING: all 4 saved positions erased, flippers back to the default UP");
        } catch (Exception e) {
            report("!! COULDN'T RESET: " + e.getMessage());
        }
    }

    /** The top line: what to do next. */
    private String nextStep() {
        if (!flippers.isConfigured(Side.LEFT) && !flippers.isConfigured(Side.RIGHT)) {
            return "NO FLIPPER SERVOS: add \"" + Flippers.LEFT_NAME + "\" and \"" + Flippers.RIGHT_NAME
                    + "\" (type Servo) to the Robot Configuration";
        }
        for (Side side : Side.values()) {
            if (!flippers.isConfigured(side)) continue;
            for (Flip flip : Flip.values()) {
                if (!savedThisRun[side.ordinal()][flip.ordinal()]) {
                    return String.format(Locale.US, "NEXT: %s until the %s flipper is %s, then press %s",
                            side == Side.LEFT ? "left stick (or D-pad)" : "right stick", side, flip,
                            saveButton(side, flip));
                }
            }
        }
        return "ALL SAVED. LB / RB move both UP / DOWN to test. Every program uses them from its next INIT.";
    }

    /** Everything below the top lines: the flippers, problems, the event log, the gamepads, the controls. */
    private void addScreen() {
        for (Side side : Side.values()) {
            if (!flippers.isConfigured(side)) {
                telemetry.addLine(side + ": !! NO \"" + configName(side) + "\" SERVO IN THE ROBOT CONFIGURATION");
                continue;
            }
            double p = position[side.ordinal()];
            telemetry.addLine(String.format(Locale.US, "%s: servo %s | UP %s (%s) | DOWN %s (%s)", side,
                    Double.isNaN(p) ? "not moved yet" : String.format(Locale.US, "%.3f", p),
                    savedText(side, Flip.UP), saveButton(side, Flip.UP),
                    savedText(side, Flip.DOWN), saveButton(side, Flip.DOWN)));
        }
        if (!flippers.readProblem().isEmpty()) {
            telemetry.addLine("!! Couldn't read the saved positions (" + flippers.readProblem() + "): save them again");
        }
        telemetry.addLine("EVENT LOG (newest first):");
        for (String line : events) telemetry.addLine("  " + line);
        telemetry.addData("Gamepad 1", gamepadText(gamepad1));
        telemetry.addData("Gamepad 2", gamepadText(gamepad2));
        telemetry.addLine("Move: left stick or D-pad = LEFT, right stick = RIGHT (up = number up)");
        telemetry.addLine("Save: X = LEFT UP, A = LEFT DOWN, Y = RIGHT UP, B = RIGHT DOWN");
        telemetry.addLine("Test: LB = both UP, RB = both DOWN | Hold BACK or both triggers 1.5 s = RESET ALL");
    }

    /** A position and where it came from. */
    private String savedText(Side side, Flip flip) {
        String from = savedThisRun[side.ordinal()][flip.ordinal()] ? "saved"
                : flippers.isSaved(side, flip) ? "saved earlier" : "default";
        return String.format(Locale.US, "%.3f %s", flippers.position(side, flip), from);
    }

    /** Runs a step; an error shows on the Driver Hub and in the robot log instead of stopping the program. */
    private void safely(Runnable step) {
        try {
            step.run();
        } catch (Exception e) {
            String text = "!! PROGRAM ERROR (send this to the programmers): " + e;
            if (!text.equals(last)) report(text);
            RobotLog.ee(LOG_TAG, e, "Flipper Position Setup error");
        }
    }

    /** The result of a button: on the "Last" line and in the event log. */
    private void report(String text) {
        last = text;
        event("  -> " + text);
    }

    /** A line in the event log (Driver Hub and robot log). */
    private void event(String text) {
        String line = String.format(Locale.US, "%5.1fs %s", getRuntime(), text);
        events.addFirst(line);
        while (events.size() > EVENTS_SHOWN) events.removeLast();
        RobotLog.ii(LOG_TAG, "%s", line);
    }

    /** What one gamepad sends right now. */
    private static String gamepadText(Gamepad g) {
        StringBuilder held = new StringBuilder();
        if (g.dpad_up) held.append(" D-pad-up");
        if (g.dpad_down) held.append(" D-pad-down");
        if (g.dpad_left) held.append(" D-pad-left");
        if (g.dpad_right) held.append(" D-pad-right");
        if (g.x) held.append(" X");
        if (g.a) held.append(" A");
        if (g.y) held.append(" Y");
        if (g.b) held.append(" B");
        if (g.left_bumper) held.append(" LB");
        if (g.right_bumper) held.append(" RB");
        if (g.left_trigger > 0.1) held.append(" LT");
        if (g.right_trigger > 0.1) held.append(" RT");
        if (g.back) held.append(" BACK");
        if (g.start) held.append(" START");
        return String.format(Locale.US, "left stick %+.2f, right stick %+.2f (up = +) | held:%s",
                0.0 - g.left_stick_y, 0.0 - g.right_stick_y, held.length() == 0 ? " nothing" : held.toString());
    }

    /** A stick as + for up (a gamepad gives - for up), from whichever gamepad is pushed farther. */
    private static double stickUp(float gamepad1Y, float gamepad2Y) {
        double one = 0.0 - gamepad1Y;
        double two = 0.0 - gamepad2Y;
        return Math.abs(two) > Math.abs(one) ? two : one;
    }

    /** Speed from a stick: 0 inside the deadband, otherwise squared (half way = a quarter of the speed). */
    private static double stickSpeed(double stick) {
        return Math.abs(stick) < STICK_DEADBAND ? 0.0 : stick * Math.abs(stick) * STICK_SPEED_PER_SEC;
    }

    private static String from(boolean onGamepad1) {
        return onGamepad1 ? " (gamepad 1)" : " (gamepad 2)";
    }

    private static String saveButton(Side side, Flip flip) {
        if (side == Side.LEFT) return flip == Flip.UP ? "X" : "A";
        return flip == Flip.UP ? "Y" : "B";
    }

    private static String configName(Side side) {
        return side == Side.LEFT ? Flippers.LEFT_NAME : Flippers.RIGHT_NAME;
    }
}
