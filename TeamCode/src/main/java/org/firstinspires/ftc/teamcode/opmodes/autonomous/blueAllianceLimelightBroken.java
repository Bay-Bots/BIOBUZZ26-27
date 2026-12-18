package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * blueAllianceLimelightBroken: the blue shooting auto for when the LIMELIGHT IS BROKEN. It never uses the
 * Limelight. The camera turret is parked, and the whole robot turns so the shooter (fixed to the robot:
 * the TeleOp FRONT) always faces the center of the blue HIVE, while it drives, waits and shoots. Same path and steps as
 * the blue shooting auto; the Pinpoint distance to the HIVE sets the spin motor's RPM.
 *
 * Place the robot exactly like the blue shooting auto: center at (-62.3, 11.6), motorFront end against the -x wall.
 *
 * All the code and settings are in LimelightBrokenAuto.java (shared with the other color). Read the
 * top of that file, and check SHOOTER_FACING_OFFSET_DEG there before the match.
 */
@Autonomous(name = "blueAllianceLimelightBroken", group = "Road Runner", preselectTeleOp = "OB TeleOp Consolidated")
public class blueAllianceLimelightBroken extends LimelightBrokenAuto {
    @Override
    protected boolean isRed() {
        return false;
    }
}
