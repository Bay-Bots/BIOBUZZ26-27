package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * blueAlliancePenaltyFarm: drives random paths around the field, keeping clear of the HIVE, the FLOWERS,
 * the wall racks and the other alliance's LOADING ZONE, then parks in the blue LOADING ZONE by 29 s.
 * Place the robot like the other blue autos. All the code and settings are in PenaltyFarmAuto.java (shared
 * with the other color) and the map is in PenaltyFarmPlanner.java.
 */
@Autonomous(name = "blueAlliancePenaltyFarm", group = "Road Runner", preselectTeleOp = "OB TeleOp Consolidated")
public class blueAlliancePenaltyFarm extends PenaltyFarmAuto {
    @Override
    protected boolean isRed() {
        return false;
    }
}
