package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * redAllianceCornerWheelPark: PARK ONLY. Starts on the red wall just RIGHT of the red LOADING ZONE (from
 * the red driver station), TeleOp FRONT pointing at the zone, and slides 6" so one wheel is in the
 * zone's corner. All the code, settings and placing instructions are in CornerWheelParkAuto.java
 * (shared with the other color).
 */
@Autonomous(name = "redAllianceCornerWheelPark", group = "Road Runner", preselectTeleOp = "OB TeleOp Consolidated")
public class redAllianceCornerWheelPark extends CornerWheelParkAuto {
    @Override
    protected boolean isRed() {
        return true;
    }
}
