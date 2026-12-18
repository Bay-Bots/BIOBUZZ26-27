# BIOBUZZ26-27

Our FTC robot code: FTC SDK 10.2, official Road Runner 1.0 for autonomous, and FTC Dashboard.

- **Road Runner tuning, MeepMeep, and writing autos:** [ROADRUNNER_GUIDE.md](ROADRUNNER_GUIDE.md)
- **Robot code:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`
  - `opmodes/`: TeleOp and autonomous op modes
  - `oysterbay/`: shared robot setup
  - `MecanumDrive.java`, `PinpointLocalizer.java`, `tuning/`: Road Runner
- **Path previewer:** `MeepMeepTesting/` runs on your laptop, not the robot. Pick **MeepMeep** in
  Android Studio's run menu and click ▶.
- **A spot's coordinates for a path:** run **coordinatePointsGet** on the robot (TeleOp list), then push
  or drive the robot there. The Driver Hub shows the spot in MeepMeep coordinates.
- **Flipper UP / DOWN positions:** run **Flipper Position Setup** on the robot (TeleOp list), move each
  flipper with its stick and save it. The TeleOp and every auto use the saved positions from their next
  INIT. See [TELEOP_CONTROLS.md](TELEOP_CONTROLS.md#setting-the-flipper-positions-flipper-position-setup).

## Deploying to the robot

Open this folder in Android Studio, connect to the Control Hub, choose **TeamCode** in the run menu,
and click ▶.

FTC programming docs: https://ftc-docs.firstinspires.org
