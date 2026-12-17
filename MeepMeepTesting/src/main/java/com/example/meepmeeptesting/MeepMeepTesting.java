package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.DriveShim;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import java.awt.Image;
import java.io.IOException;
import java.io.InputStream;

import javax.imageio.ImageIO;

/**
 * MeepMeep: preview a Road Runner auto on your laptop, no robot needed.
 *
 * HOW TO USE IT
 *   1. In Android Studio, pick "MeepMeep" in the run menu at the top (where it normally says "TeamCode")
 *      and click the green Run arrow. A window opens and the robot drives the path on a loop.
 *        - Drag the bar at the bottom of the window to scrub through the path.
 *        - Hover over the field and press C to copy that spot's "x, y" (in inches) to the clipboard.
 *        - To get a spot's coordinates from the real robot, run coordinatePointsGet on the robot and
 *          push or drive the robot there.
 *   2. Change the path below, run it again, repeat until it looks right.
 *   3. Copy everything between "PATH START" and "PATH END" into the same spot in
 *      TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/autonomous/redAllianceAndWeAreBetterTeamSoYeah.java
 *      The code is identical on purpose, so it can be pasted back and forth.
 *   4. Set the run menu back to "TeamCode" before you deploy to the robot.
 *
 * ROAD RUNNER COORDINATES (inches and radians)
 *   +x = the direction the robot faces at the start, +y = the robot's LEFT.
 *   Heading 0 = facing +x. Positive angles turn counter-clockwise (left): Math.toRadians(90) faces +y.
 *   In the window, (0, 0) is the center of the BIOBUZZ field, +x points right and +y points up, and the
 *   axis numbers are inches. Each field tile is 24". The paths below are
 *   redAllianceAndWeAreBetterTeamSoYeah's, in these field coordinates, so START_POSE is where the robot
 *   really starts. RR Example Auto's path is start-relative instead: to preview it, paste its path here,
 *   set START_POSE to (0, 0, 0) and run just that path (myBot.runAction(path)).
 */
public class MeepMeepTesting {

    // Where the robot starts. Keep this the same as START_POSE in redAllianceAndWeAreBetterTeamSoYeah
    // and coordinatePointsGet.
    public static final Pose2d START_POSE = new Pose2d(62.3, -11.6, Math.toRadians(0));

    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800); // window size in pixels

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Copy these from MecanumDrive.PARAMS so the preview moves like the real robot:
                //   maxVel = maxWheelVel, maxAccel = maxProfileAccel, maxAngVel, maxAngAccel,
                //   trackWidth = trackWidthTicks * inPerTick (inches).
                // Track width 17.8 in = trackWidthTicks 9000 * inPerTick (December 2026).
                // MeepMeep also slows down at maxAccel; the robot slows down at minProfileAccel (-30),
                // so real runs take a little longer than the preview.
                .setConstraints(50, 50, Math.PI, Math.PI, 17.8)
                // Robot size in inches (width, length). Measure yours.
                .setDimensions(18, 18)
                .build();

        // Same variable names as the autos, so path code can be pasted back and forth. spin and intake are
        // for paths that use them, like RR Example Auto's. redAllianceAndWeAreBetterTeamSoYeah runs its
        // motors between its paths instead (see the SleepActions after PATH END).
        DriveShim drive = myBot.getDrive();
        SpinMotor spin = new SpinMotor();
        Intake intake = new Intake();

        // ============================== PATH START ==============================
        // Start -> second spot, under the center structure.
        Action toSecondSpot = drive.actionBuilder(START_POSE)
                // 1) Leave the wall moving down and to the left (-135): away from the wall the robot faces,
                //    and toward the gap under the center structure.
                .setTangent(Math.toRadians(-135))
                // 2) Go under the center structure, through (0, -39), moving toward -x (the last 180). The
                //    robot faces -90 there, so it turns clockwise (right) the whole way from 0 to -180; 90
                //    would turn it the other way. It keeps moving into the next spline. A higher y (like
                //    -38) passes closer to the center structure, a lower one (like -43) farther away. -39 leaves
                //    about 1" between an 18" robot and the structure's bottom-right corner; -37 or higher hits it.
                .splineToSplineHeading(new Pose2d(0, -39, Math.toRadians(-90)), Math.toRadians(180))
                // 3) Come up to the second spot (-53.7, -23), facing -180, arriving moving up and to the
                //    left (135). It stops there.
                .splineToSplineHeading(new Pose2d(-53.7, -23, Math.toRadians(-180)), Math.toRadians(135))
                .build();

        // Second spot -> third spot.
        Action toThirdSpot = drive.actionBuilder(new Pose2d(-53.7, -23, Math.toRadians(-180)))
                // 4) Leave moving down and to the right (-45), away from the wall element in front of the
                //    robot.
                .setTangent(Math.toRadians(-45))
                // 5) Spline to the third spot (-47.1, -57.6), turning counter-clockwise from -180 to -90 on
                //    the way. It gets there moving toward -y (the last -90), front first.
                .splineToLinearHeading(new Pose2d(-47.1, -57.6, Math.toRadians(-90)), Math.toRadians(-90))
                .build();
        // =============================== PATH END ===============================

        // The auto's steps between and around the two paths, with how long each takes. This shows the
        // longest run (about 30 s): the second side is UP, and both shots wait the full 4 s for the
        // turret to lock on and the spin motor to get up to speed.
        myBot.runAction(new SequentialAction(
                new SleepAction(4 + 3),   // shootAllBalls(): up to 4 s to lock on + get up to speed, 3 s feeding
                toSecondSpot,
                new SleepAction(0.75 + 1 + 5), // emptyFlower(): flippers down + back up 3" (0.75 s until they're all the way down), slam at 0.5 power for 1 s, intake 5 s, flippers up (shown standing still)
                new SleepAction(2),       // getSecondSide(): 2 s at most
                new SleepAction(4 + 3),   // shootAllBalls() again, only if the second side is UP
                toThirdSpot));

        // Background: the BIOBUZZ field picture in MeepMeepTesting/src/main/resources/biobuzz-field.png.
        // MeepMeep stretches it over the whole field (-72 to +72 in on both axes, (0, 0) = center).
        // To use a different picture, replace that file with another square picture of the whole field.
        Image field = loadField();
        if (field != null) {
            meepMeep.setBackground(field).setDarkMode(false);
        } else {
            meepMeep.setBackground(MeepMeep.Background.GRID_GRAY).setDarkMode(true);
        }
        meepMeep.setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }

    /** Reads the BIOBUZZ field picture, or returns null (plain grid instead) if it's missing. */
    private static Image loadField() {
        try (InputStream in = MeepMeepTesting.class.getResourceAsStream("/biobuzz-field.png")) {
            return in == null ? null : ImageIO.read(in);
        } catch (IOException e) {
            return null;
        }
    }

    // MeepMeep can't move real motors, so these stand-ins only take about as long as the real ones.
    // They have the same names as the real SpinMotor and Intake in RoadRunnerExampleAuto.

    static class SpinMotor {
        Action start()            { return new SleepAction(0); }    // instant on the robot
        Action waitUntilAtSpeed() { return new SleepAction(0.25); } // up to speed and locked on (2 s at most)
        Action stop()             { return new SleepAction(0); }
    }

    static class Intake {
        Action on()        { return new SleepAction(0); }
        Action backwards() { return new SleepAction(0); }
        Action off()       { return new SleepAction(0); }
        Action feed()      { return new SleepAction(1.5); } // FEED_TIME_SEC on the robot
    }
}
