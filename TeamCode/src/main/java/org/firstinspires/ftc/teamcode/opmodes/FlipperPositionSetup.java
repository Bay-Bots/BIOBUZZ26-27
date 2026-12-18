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
 * FLIPPER POSITION SETUP: move the two flipper servos by hand and save where each one is UP and DOWN.
 * The four positions (LEFT UP, LEFT DOWN, RIGHT UP, RIGHT DOWN) are saved on the Control Hub, and every
 * program that moves the flippers (OB TeleOp Consolidated, the shooting autos, the Limelight-broken autos
 * and the park autos) reads them at INIT through Flippers.java. So once the four are saved, all of those
 * programs use them, with no code change and no deploy. Run this again any time to change one.
 *
 * Nothing moves until you press PLAY and touch a control. Keep hands clear of the flippers.
 *
 * CONTROLS (either gamepad): the left half of the gamepad is the LEFT flipper, the right half the RIGHT one.
 *   Left stick up/down    move the LEFT flipper (push farther to go faster, a little for fine moves)
 *   Right stick up/down   move the RIGHT flipper
 *   D-pad up / down       save where the LEFT flipper is as its UP / DOWN position
 *   Y / A                 save where the RIGHT flipper is as its UP / DOWN position
 *   X                     test: flip both to their other saved position (UP <-> DOWN), like X in the TeleOp
 *   B (hold 1.5 s)        RESET EVERYTHING: forget all 4 saved positions (every program goes back to the
 *                         defaults in Flippers.java) and start this program over, as if it had just been
 *                         opened. A hold, not a tap, so a bumped button can't wipe them. The flippers don't move.
 *
 * A save is refused if it is the same as that flipper's other position saved in this run (UP and DOWN would
 * be equal):
 * move the flipper with its stick first. The "Gamepad 1/2" lines show what the sticks read.
 * Moving a flipper by hand doesn't count: a servo can't tell the program where it is, so only the sticks
 * and X change the number that gets saved.
 *
 * DEBUGGING THE GAMEPAD: the Driver Hub shows what each gamepad sends ("Gamepad 1" / "Gamepad 2" lines), and an
 * event log of every button press and what it did (also in the robot log, tag "FlipperSetup"). If a button
 * shows nothing when you press it, the program never got it: check the gamepad (Start + A makes a gamepad
 * gamepad 1). On a Logitech gamepad with its MODE light on, the D-pad and the left stick are SWAPPED (the
 * left stick then saves and the D-pad moves): press MODE so the light is off. Both gamepads work here.
 *
 * HOW TO
 *   1. INIT, then PLAY.
 *   2. Left stick until the LEFT flipper is where it should be UP, then press D-pad up.
 *      Left stick until it is where it should be DOWN, then press D-pad down.
 *   3. The same for the RIGHT flipper: right stick, then Y for UP and A for DOWN.
 *   4. Press X a few times: both flippers flip DOWN and UP the way the TeleOp and the autos will flip them.
 *      To fix a position, move that flipper from there with its stick and save it again.
 * The top line walks through all four in this order every run; positions saved in an earlier run show as
 * "saved earlier" (the other programs still use them until you replace them).
 * Each save goes into the file right away (the "Last" line says so), so you can stop at any time. The top
 * line of the Driver Hub says what to do next.
 *
 * A servo can't tell the program where it is, so the first time you move a flipper it goes to its UP
 * position (saved, or the default in Flippers.java; every program puts it there at INIT) and moves from
 * there. Pushing a stick up moves its flipper toward UP. Until that flipper's UP and DOWN are both saved,
 * which way is UP comes from FLIPPER_*_DOWN_WAY in Flippers.java and may be the wrong way round; from the
 * next run after they are saved, it goes by them.
 */
@TeleOp(name = "Flipper Position Setup", group = "OB")
public class FlipperPositionSetup extends LinearOpMode {

    // How fast a flipper moves with its stick all the way over, in servo position (0 to 1) per second.
    // 0.25 is 75 degrees a second on a 300-degree servo. The speed goes with the square of the push, so
    // half way is a quarter of the speed: push a little for fine moves.
    private static final double MAX_SPEED_PER_SEC = 0.25;
    private static final double STICK_DEADBAND = 0.05;
    // A saved UP and DOWN closer together than this (servo position) get a warning: that flipper would
    // barely move. 0.02 is 6 degrees on a 300-degree servo.
    private static final double MIN_TRAVEL = 0.02;
    // How long B must be held to reset (forget) all four saved positions
    private static final double RESET_HOLD_SEC = 1.5;
    // How many events the Driver Hub's event log shows
    private static final int EVENTS_SHOWN = 4;
    private static final String LOG_TAG = "FlipperSetup";

    private Flippers flippers;
    // Where each servo was sent, [side]. NaN = this program hasn't moved it yet, so where it is isn't known.
    private final double[] position = { Double.NaN, Double.NaN };
    // +1 if a higher servo position is toward UP, -1 if lower, [side]: so pushing a stick up moves its
    // flipper toward UP. Worked out once at INIT, so the sticks never change direction while it runs.
    private final int[] upWay = new int[2];
    private String last = "nothing yet";   // what the last button did, for the Driver Hub
    private final ArrayDeque<String> events = new ArrayDeque<>();   // newest first, for the Driver Hub
    private final boolean[] movedThisHold = new boolean[2];          // [side]: logs a stick move once per push
    // Which positions were saved in THIS run, [side][flip]. The top line walks through all four in order
    // (LEFT UP, LEFT DOWN, RIGHT UP, RIGHT DOWN) by these, so positions saved in an earlier run don't make it
    // skip ahead: they show as "saved earlier" and still count for the other programs until replaced.
    private final boolean[][] savedThisRun = new boolean[2][2];

    private final Edge dpadUp = new Edge(), dpadDown = new Edge(), buttonY = new Edge(), buttonA = new Edge();
    private final Edge buttonX = new Edge(), buttonB = new Edge();
    // When B started being held (NaN: not held), and whether this hold already reset (let go to reset again).
    // Starts "done" so a B held at PLAY doesn't count.
    private double resetHeldSince = Double.NaN;
    private boolean resetDoneThisHold = true;

    /** Rising-edge detector for a button (the same as OB TeleOp Consolidated's). */
    private static final class Edge {
        private boolean last = true;   // true: a button held at the start doesn't count
        boolean pressed(boolean now) {
            boolean pressed = now && !last;
            last = now;
            return pressed;
        }
    }

    @Override
    public void runOpMode() {
        flippers = new Flippers(hardwareMap);   // also reads the positions saved before
        for (Side side : Side.values()) upWay[side.ordinal()] = upWayFor(side);
        telemetry.setMsTransmissionInterval(100);

        // INIT: nothing moves
        while (opModeInInit()) {
            telemetry.addLine(">> Press PLAY, then move the flippers with the sticks. Nothing moves before that.");
            showPositions();
            telemetry.update();
            sleep(50);
        }

        double lastSec = getRuntime();
        while (opModeIsActive()) {
            double now = getRuntime();
            double dt = Math.min(now - lastSec, 0.1);
            lastSec = now;

            // Read both gamepads once for this loop: a control works from either one
            double leftStick = stickUp(gamepad1.left_stick_y, gamepad2.left_stick_y);
            double rightStick = stickUp(gamepad1.right_stick_y, gamepad2.right_stick_y);
            boolean dpadUpHeld = gamepad1.dpad_up || gamepad2.dpad_up;
            boolean dpadDownHeld = gamepad1.dpad_down || gamepad2.dpad_down;
            boolean yHeld = gamepad1.y || gamepad2.y;
            boolean aHeld = gamepad1.a || gamepad2.a;
            boolean xHeld = gamepad1.x || gamepad2.x;
            boolean bHeld = gamepad1.b || gamepad2.b;

            // MOVE (stick up = toward UP)
            moveWithStick(Side.LEFT, leftStick, dt);
            moveWithStick(Side.RIGHT, rightStick, dt);

            // SAVE (each press goes in the event log, then what it did)
            if (dpadUp.pressed(dpadUpHeld)) {
                event("D-pad up pressed" + from(gamepad1.dpad_up));
                save(Side.LEFT, Flip.UP);
            }
            if (dpadDown.pressed(dpadDownHeld)) {
                event("D-pad down pressed" + from(gamepad1.dpad_down));
                save(Side.LEFT, Flip.DOWN);
            }
            if (buttonY.pressed(yHeld)) {
                event("Y pressed" + from(gamepad1.y));
                save(Side.RIGHT, Flip.UP);
            }
            if (buttonA.pressed(aHeld)) {
                event("A pressed" + from(gamepad1.a));
                save(Side.RIGHT, Flip.DOWN);
            }

            // TEST: what X does in the TeleOp, with the positions saved so far
            if (buttonX.pressed(xHeld)) { event("X pressed" + from(gamepad1.x)); testFlip(); }

            // RESET: hold B
            if (buttonB.pressed(bHeld)) event("B pressed" + from(gamepad1.b) + ": keep holding to RESET EVERYTHING");
            updateReset(bHeld, now);

            telemetry.addLine(">> " + nextStep());
            telemetry.addData("Last", last);
            showEvents();
            showPositions();
            telemetry.update();
            sleep(20);
        }
    }

    /** The result of a button: on the "Last" line and in the event log. */
    private void report(String text) {
        last = text;
        event("  -> " + text);
    }

    /** Adds a line to the event log (Driver Hub and robot log). */
    private void event(String text) {
        String line = String.format(Locale.US, "%5.1fs %s", getRuntime(), text);
        events.addFirst(line);
        while (events.size() > EVENTS_SHOWN) events.removeLast();
        RobotLog.ii(LOG_TAG, "%s", line);
    }

    /** " (gamepad 1)" or " (gamepad 2)": which gamepad a press came from (gamepad 1 if both). */
    private static String from(boolean onGamepad1) {
        return onGamepad1 ? " (gamepad 1)" : " (gamepad 2)";
    }

    /** A stick read as + for up (the gamepad gives - for up), from whichever gamepad is pushed farther. */
    private static double stickUp(float gamepad1Y, float gamepad2Y) {
        double one = 0.0 - gamepad1Y, two = 0.0 - gamepad2Y;   // 0.0 - : a released stick is +0.0, not -0.0
        return Math.abs(two) > Math.abs(one) ? two : one;
    }

    /** The event log, newest first. */
    private void showEvents() {
        telemetry.addLine("EVENT LOG (newest first):");
        if (events.isEmpty()) telemetry.addLine("  nothing yet: press a button or push a stick");
        for (String line : events) telemetry.addLine("  " + line);
        telemetry.addLine();
    }

    /** Everything one gamepad sends right now, so you can see whether the program gets each press. */
    private static String gamepadText(Gamepad g) {
        StringBuilder held = new StringBuilder();
        if (g.dpad_up) held.append(" D-pad-up");
        if (g.dpad_down) held.append(" D-pad-down");
        if (g.dpad_left) held.append(" D-pad-left");
        if (g.dpad_right) held.append(" D-pad-right");
        if (g.a) held.append(" A");
        if (g.b) held.append(" B");
        if (g.x) held.append(" X");
        if (g.y) held.append(" Y");
        if (g.left_bumper) held.append(" LB");
        if (g.right_bumper) held.append(" RB");
        if (g.left_trigger > 0.1) held.append(" LT");
        if (g.right_trigger > 0.1) held.append(" RT");
        if (g.left_stick_button) held.append(" LS-button");
        if (g.right_stick_button) held.append(" RS-button");
        if (g.back) held.append(" BACK");
        if (g.start) held.append(" START");
        return String.format(Locale.US, "left stick x %+.2f y %+.2f | right stick x %+.2f y %+.2f (up = -) | held:%s",
                0.0 + g.left_stick_x, 0.0 + g.left_stick_y, 0.0 + g.right_stick_x, 0.0 + g.right_stick_y,
                held.length() == 0 ? " nothing" : held.toString());
    }

    /** Moves a flipper by its stick: the farther the push, the faster (squared, for fine control). */
    private void moveWithStick(Side side, double stick, double dt) {
        int i = side.ordinal();
        if (Math.abs(stick) < STICK_DEADBAND) {
            if (movedThisHold[i]) {
                event(String.format(Locale.US, "%s let go: %s servo at %.3f", stickName(side), side, position[i]));
            }
            movedThisHold[i] = false;
            return;
        }
        if (!flippers.isConfigured(side)) return;
        if (!movedThisHold[i]) {
            event(String.format(Locale.US, "%s pushed %s: moving the %s flipper", stickName(side),
                    stick > 0 ? "up" : "down", side));
        }
        movedThisHold[i] = true;
        if (Double.isNaN(position[i])) position[i] = flippers.position(side, Flip.UP);   // first move: from UP
        position[i] = Range.clip(position[i] + upWay[i] * stick * Math.abs(stick) * MAX_SPEED_PER_SEC * dt,
                0.0, 1.0);
        flippers.moveTo(side, position[i]);
    }

    /** Saves where a flipper is now as its UP or DOWN position, in the file every flipper program reads. */
    private void save(Side side, Flip flip) {
        int i = side.ordinal();
        if (!flippers.isConfigured(side)) {
            report("NOT SAVED: no \"" + configName(side) + "\" in the Robot Configuration");
            return;
        }
        if (Double.isNaN(position[i])) {
            report("NOT SAVED: move the " + side + " flipper first (" + stickName(side) + " or X)");
            return;
        }
        Flip other = flip == Flip.UP ? Flip.DOWN : Flip.UP;
        // Only against a position saved in THIS run: one saved earlier (maybe wrong, maybe equal to the other)
        // is being replaced, and must never block saving its replacement.
        if (savedThisRun[i][other.ordinal()] && Math.abs(position[i] - flippers.position(side, other)) < MIN_TRAVEL) {
            report(String.format(Locale.US, "NOT SAVED: %s %s would be the same as its saved %s (%.3f). Move it with"
                    + " the %s first and watch its servo number change", side, flip, other,
                    flippers.position(side, other), stickName(side)));
            return;
        }
        try {
            flippers.save(side, flip, position[i]);
            savedThisRun[i][flip.ordinal()] = true;
            // The file keeps 4 decimals: send the servo to exactly what was saved (a tiny change, if any)
            position[i] = flippers.position(side, flip);
            flippers.moveTo(side, position[i]);
            report(String.format(Locale.US, "SAVED %s %s = %.3f (%d of 4 saved)", side, flip, position[i],
                    flippers.savedCount()));
        } catch (Exception e) {
            report("!! COULDN'T SAVE " + side + " " + flip + ": " + e.getMessage());
        }
    }

    /**
     * B held for RESET_HOLD_SEC: RESET EVERYTHING (once per hold). Forgets all four saved positions and starts
     * this program over: the flippers count as not moved yet, and the sticks go back to the default directions.
     */
    private void updateReset(boolean held, double now) {
        if (!held) {
            resetHeldSince = Double.NaN;
            resetDoneThisHold = false;
            return;
        }
        if (resetDoneThisHold) return;
        if (Double.isNaN(resetHeldSince)) resetHeldSince = now;
        double left = RESET_HOLD_SEC - (now - resetHeldSince);
        if (left > 0.0) {
            last = String.format(Locale.US, "Keep holding B to RESET EVERYTHING: %.1f s", left);
            return;
        }
        resetDoneThisHold = true;
        try {
            flippers.clearSaved();
            for (Side side : Side.values()) {
                position[side.ordinal()] = Double.NaN;          // not moved yet, as at the start
                savedThisRun[side.ordinal()][0] = savedThisRun[side.ordinal()][1] = false;
                upWay[side.ordinal()] = upWayFor(side);         // nothing saved: the default directions
            }
            report("RESET EVERYTHING: all 4 saved positions forgotten, program started over (flippers not moved)."
                    + " Every program uses the defaults until you save new ones");
        } catch (Exception e) {
            report("!! COULDN'T RESET: " + e.getMessage());
        }
    }

    /** X: both flippers to their other position, UP <-> DOWN, the saved ones (defaults for any not saved). */
    private void testFlip() {
        Flip to = otherFlip();
        flippers.setFlip(to);
        StringBuilder text = new StringBuilder("X: both flippers " + to);
        for (Side side : Side.values()) {
            if (!flippers.isConfigured(side)) continue;
            position[side.ordinal()] = flippers.position(side, to);
            text.append(String.format(Locale.US, " | %s %.3f%s", side, position[side.ordinal()],
                    flippers.isSaved(side, to) ? "" : " (default, not saved)"));
        }
        report(text.toString());
    }

    /**
     * The flip X goes to: the other one from where the flippers are now (DOWN if they are nearer UP, UP if
     * they are nearer DOWN), so every press moves them. UP first if this program hasn't moved them yet.
     */
    private Flip otherFlip() {
        double fromUp = 0.0, fromDown = 0.0;
        boolean moved = false;
        for (Side side : Side.values()) {
            double p = position[side.ordinal()];
            if (Double.isNaN(p)) continue;
            moved = true;
            fromUp += Math.abs(p - flippers.position(side, Flip.UP));
            fromDown += Math.abs(p - flippers.position(side, Flip.DOWN));
        }
        if (!moved) return Flip.UP;
        return fromUp <= fromDown ? Flip.DOWN : Flip.UP;
    }

    /**
     * +1 if a higher servo position is toward UP for this flipper, -1 if lower: from its saved UP and DOWN if
     * both are saved, otherwise from FLIPPER_*_DOWN_WAY in Flippers.java.
     */
    private int upWayFor(Side side) {
        if (flippers.isSaved(side, Flip.UP) && flippers.isSaved(side, Flip.DOWN)) {
            double up = flippers.position(side, Flip.UP);
            double down = flippers.position(side, Flip.DOWN);
            if (up != down) return up > down ? 1 : -1;
        }
        return Flippers.downWay(side) > 0 ? -1 : 1;
    }

    /** The top line: what to do next. */
    private String nextStep() {
        if (!flippers.isConfigured(Side.LEFT) && !flippers.isConfigured(Side.RIGHT)) {
            return "NO FLIPPER SERVOS: add \"" + Flippers.LEFT_NAME + "\" and \"" + Flippers.RIGHT_NAME
                    + "\" to the Robot Configuration";
        }
        for (Side side : Side.values()) {
            if (!flippers.isConfigured(side)) continue;
            for (Flip flip : Flip.values()) {
                if (!savedThisRun[side.ordinal()][flip.ordinal()]) {
                    return String.format(Locale.US, "Next: %s until the %s flipper is %s, then press %s",
                            stickName(side), side, flip, saveButton(side, flip));
                }
            }
        }
        if (flippers.bothConfigured()) {
            return "All 4 saved. Press X to test. Every flipper program uses them from its next INIT.";
        }
        return "Saved for the flipper in the Robot Configuration. Add the other one to set its positions.";
    }

    /** The two flippers, how many positions are saved, any warnings, and the controls. */
    private void showPositions() {
        for (Side side : Side.values()) {
            if (!flippers.isConfigured(side)) {
                telemetry.addData(side + " flipper", "NO \"%s\" IN THE ROBOT CONFIGURATION", configName(side));
                continue;
            }
            double p = position[side.ordinal()];
            telemetry.addData(side + " flipper", Double.isNaN(p) ? "servo not moved yet"
                    : String.format(Locale.US, "servo at %.3f%s", p, atText(side, p)));
            double up = flippers.position(side, Flip.UP);
            double down = flippers.position(side, Flip.DOWN);
            telemetry.addLine(String.format(Locale.US, "    UP %s   DOWN %s   (%.0f deg apart)",
                    savedText(side, Flip.UP), savedText(side, Flip.DOWN),
                    Math.abs(up - down) * Flippers.FLIPPER_SERVO_RANGE_DEG));
            if (flippers.isSaved(side, Flip.UP) && flippers.isSaved(side, Flip.DOWN)
                    && Math.abs(up - down) < MIN_TRAVEL) {
                telemetry.addLine("!! " + side + " UP and DOWN are almost the same: that flipper would barely move");
            }
        }
        telemetry.addData("Gamepad 1", gamepadText(gamepad1));
        telemetry.addData("Gamepad 2", gamepadText(gamepad2));
        telemetry.addData("Saved", "%d of 4 this run, %d of 4 in the file on the Control Hub (FIRST/settings/%s)",
                savedThisRunCount(), flippers.savedCount(), Flippers.FILE_NAME);
        if (!flippers.readProblem().isEmpty()) {
            telemetry.addLine("!! Couldn't read the saved positions (" + flippers.readProblem() + "): save them again");
        }
        telemetry.addLine();
        telemetry.addLine("Left stick: move LEFT    D-pad up / down: save LEFT as UP / DOWN");
        telemetry.addLine("Right stick: move RIGHT  Y / A: save RIGHT as UP / DOWN");
        telemetry.addLine("X: flip both to their other saved position (UP <-> DOWN), like X in the TeleOp");
        telemetry.addLine("Hold B 1.5 s: RESET EVERYTHING (forget all 4 saved positions, start over)");
        telemetry.addLine("Either gamepad works. Logitech: MODE light ON swaps the D-pad and left stick: turn it OFF");
    }

    /** A position for the Driver Hub, and whether it is saved. */
    private String savedText(Side side, Flip flip) {
        String state = savedThisRun[side.ordinal()][flip.ordinal()] ? "saved"
                : flippers.isSaved(side, flip) ? "saved earlier" : "NOT SAVED (default)";
        return String.format(Locale.US, "%.3f %s", flippers.position(side, flip), state);
    }

    private int savedThisRunCount() {
        int count = 0;
        for (boolean[] row : savedThisRun) for (boolean saved : row) if (saved) count++;
        return count;
    }

    /** " = UP" or " = DOWN" if the servo is at that position (as far as the Driver Hub shows). */
    private String atText(Side side, double p) {
        if (Math.abs(p - flippers.position(side, Flip.UP)) < 0.0005) return " = UP";
        if (Math.abs(p - flippers.position(side, Flip.DOWN)) < 0.0005) return " = DOWN";
        return "";
    }

    private static String stickName(Side side) {
        return side == Side.LEFT ? "left stick" : "right stick";
    }

    private static String saveButton(Side side, Flip flip) {
        if (side == Side.LEFT) return flip == Flip.UP ? "D-pad up" : "D-pad down";
        return flip == Flip.UP ? "Y" : "A";
    }

    private static String configName(Side side) {
        return side == Side.LEFT ? Flippers.LEFT_NAME : Flippers.RIGHT_NAME;
    }
}
