package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * redAlliancePenaltyFarm: drives random paths around the field, keeping clear of the HIVE, the FLOWERS,
 * the wall racks and the other alliance's LOADING ZONE, then parks in the red LOADING ZONE by 29 s.
 * Place the robot like the other red autos. All the code and settings are in PenaltyFarmAuto.java (shared
 * with the other color) and the map is in PenaltyFarmPlanner.java.
 */
@Autonomous(name = "redAlliancePenaltyFarm", group = "Road Runner", preselectTeleOp = "OB TeleOp Consolidated")
public class redAlliancePenaltyFarm extends PenaltyFarmAuto {
    @Override
    protected boolean isRed() {
        return true;
    }
}
