package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * blueAllianceCornerWheelPark: PARK ONLY. Starts on the blue wall just RIGHT of the blue LOADING ZONE
 * (from the blue driver station), TeleOp FRONT pointing at the zone, and slides 6" so one wheel is in
 * the zone's corner. All the code, settings and placing instructions are in CornerWheelParkAuto.java
 * (shared with the other color).
 */
@Autonomous(name = "blueAllianceCornerWheelPark", group = "Road Runner", preselectTeleOp = "OB TeleOp Consolidated")
public class blueAllianceCornerWheelPark extends CornerWheelParkAuto {
    @Override
    protected boolean isRed() {
        return false;
    }
}
