package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * redAllianceCrossWaitShootPark: drives to the other side of the field, waits 10 s, turns to face our
 * near CELL and shoots, then parks in the red LOADING ZONE. Place the robot like the red shooting auto.
 * All the code and settings are in CrossWaitShootParkAuto.java (shared with the other color).
 */
@Autonomous(name = "redAllianceCrossWaitShootPark", group = "Road Runner", preselectTeleOp = "OB TeleOp Consolidated")
public class redAllianceCrossWaitShootPark extends CrossWaitShootParkAuto {
    @Override
    protected boolean isRed() {
        return true;
    }
}
