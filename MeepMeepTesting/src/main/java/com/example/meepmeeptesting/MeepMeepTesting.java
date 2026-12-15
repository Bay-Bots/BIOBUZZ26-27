package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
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
 *      TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/autonomous/RoadRunnerExampleAuto.java
 *      The code is identical on purpose, so it can be pasted back and forth.
 *   4. Set the run menu back to "TeamCode" before you deploy to the robot.
 *
 * ROAD RUNNER COORDINATES (inches and radians)
 *   +x = the direction the robot faces at the start, +y = the robot's LEFT.
 *   Heading 0 = facing +x. Positive angles turn counter-clockwise (left): Math.toRadians(90) faces +y.
 *   In the window, (0, 0) is the center of the BIOBUZZ field, +x points right and +y points up, and the
 *   axis numbers are inches. Each field tile is 24". This example uses start-relative coordinates, so it
 *   starts in the middle of the field; for real autos, set START_POSE to where the robot really starts.
 */
public class MeepMeepTesting {

    // Where the robot starts. Keep this the same as START_POSE in RoadRunnerExampleAuto and coordinatePointsGet.
    public static final Pose2d START_POSE = new Pose2d(0, 0, Math.toRadians(0));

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

        // Same variable names as RoadRunnerExampleAuto, so the path code below works in both files.
        DriveShim drive = myBot.getDrive();
        Shooter shooter = new Shooter();
        Intake intake = new Intake();

        // ============================== PATH START ==============================
        Action path = drive.actionBuilder(START_POSE)
                // 1) Start the shooter and, at the same time, drive forward 24" to the shooting spot.
                //    afterTime(0, X) = "start X now and keep going" (X runs in parallel with the driving).
                .afterTime(0, shooter.spinUp())
                .lineToX(24)
                // 2) Stop and shoot. stopAndAdd(X) = "stop driving, do X, wait for it to finish".
                .stopAndAdd(shooter.shoot())
                // 3) Slide to the pickup spot, turning to face it on the way (90 degrees = facing +y).
                .strafeToLinearHeading(new Vector2d(30, 18), Math.toRadians(90))
                // 4) Intake on, creep 18" forward through the pickup at 10 in/s, then intake off.
                .afterTime(0, intake.on())
                .strafeTo(new Vector2d(30, 36), new TranslationalVelConstraint(10))
                .stopAndAdd(intake.off())
                // 5) Back to the shooting spot, turning to face forward again. Shoot, then stop the flywheels.
                .strafeToLinearHeading(new Vector2d(24, 0), Math.toRadians(0))
                .stopAndAdd(shooter.shoot())
                .stopAndAdd(shooter.stop())
                // 6) Park with a smooth curve.
                //    setTangent(angle) = the direction the robot starts MOVING (0 = toward +x).
                //    splineTo(point, angle) = drive to the point, arriving while moving in that direction.
                .setTangent(Math.toRadians(0))
                .splineTo(new Vector2d(48, 24), Math.toRadians(90))
                .build();
        // =============================== PATH END ===============================

        myBot.runAction(path);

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
    // They have the same names as the real Shooter and Intake in RoadRunnerExampleAuto.

    static class Shooter {
        Action spinUp() { return new SleepAction(0); }   // instant on the robot
        Action shoot()  { return new SleepAction(1.0); } // about 1 second on the robot (wait for speed + fire)
        Action stop()   { return new SleepAction(0); }
    }

    static class Intake {
        Action on()  { return new SleepAction(0); }
        Action off() { return new SleepAction(0); }
    }
}
