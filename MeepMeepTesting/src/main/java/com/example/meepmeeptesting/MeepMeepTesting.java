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

/**
 * MeepMeep: preview a Road Runner auto on your laptop, no robot needed.
 *
 * HOW TO USE IT
 *   1. In Android Studio, pick "MeepMeep" in the run menu at the top (where it normally says "TeamCode")
 *      and click the green Run arrow. A window opens and the robot drives the path on a loop.
 *        - Drag the bar at the bottom of the window to scrub through the path.
 *        - Hover over the field and press C to copy that spot's "x, y" (in inches) to the clipboard.
 *   2. Change the path below, run it again, repeat until it looks right.
 *   3. Copy everything between "PATH START" and "PATH END" into the same spot in
 *      TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/autonomous/RoadRunnerExampleAuto.java
 *      The code is identical on purpose, so it can be pasted back and forth.
 *   4. Set the run menu back to "TeamCode" before you deploy to the robot.
 *
 * ROAD RUNNER COORDINATES (inches and radians)
 *   +x = the direction the robot faces at the start, +y = the robot's LEFT.
 *   Heading 0 = facing +x. Positive angles turn counter-clockwise (left): Math.toRadians(90) faces +y.
 *   This example uses start-relative coordinates: (0, 0) is wherever the robot starts (the middle of the
 *   window). In the window, +x points right and +y points up. The axis numbers are inches; the grid
 *   squares are 18" (FTC field tiles are 24").
 */
public class MeepMeepTesting {

    // Where the robot starts. Keep this the same as START_POSE in RoadRunnerExampleAuto.
    public static final Pose2d START_POSE = new Pose2d(0, 0, Math.toRadians(0));

    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800); // window size in pixels

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Copy these from MecanumDrive.PARAMS so the preview moves like the real robot:
                //   maxVel = maxWheelVel, maxAccel = maxProfileAccel, maxAngVel, maxAngAccel,
                //   trackWidth = trackWidthTicks * inPerTick (inches).
                // 15 is only a placeholder track width until tuning step 6 (Angular Ramp) measures the real one.
                // MeepMeep also slows down at maxAccel; the robot slows down at minProfileAccel (-30),
                // so real runs take a little longer than the preview.
                .setConstraints(50, 50, Math.PI, Math.PI, 15)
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

        // MeepMeep 0.1.7 has field pictures only up to the 2025-26 season, so we use a plain grid.
        meepMeep.setBackground(MeepMeep.Background.GRID_GRAY)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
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
