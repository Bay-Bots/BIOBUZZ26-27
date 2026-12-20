# OB TeleOp Consolidated - controls

## INIT (before Play)
| Button (gamepad 1) | Does |
|---|---|
| X | BLUE alliance (turret looks for tags 38-45) |
| B | RED alliance (tags 30-37) |

It starts on the alliance of the last auto. Until Play the light shows the alliance (red / blue). If an auto ran in the last 5 minutes, the odometry starts where the auto ended (the Driver Hub "Odometry" line says so).

## Gamepad 1 - the only gamepad (gamepad 2 does nothing; D-pad up does nothing)
| Control | Does |
|---|---|
| Left stick | drive / strafe |
| Right stick | turn |
| B (hold) | fast mode |
| X | flippers up / down (to the positions saved with Flipper Position Setup) |
| RT (hold) | intakeLeft in (only intakeLeft) |
| LT (press) | intakeRight ON; press again: OFF (the intake only, not the spin motor) |
| RB (hold) | both intake motors out (wins over RT and LT) |
| D-pad down (press) | spin motor ON; press again: OFF (it coasts down, no hard brake) |
| D-pad left / right (hold) | turn the turret by hand (turret MANUAL, light violet) |
| Y | turret back to AUTO (Limelight lock) |

## Reading the robot
- **Top line of the Driver Hub**: `READY TO SHOOT` or what it waits for (`SPIN OFF: press D-pad down`, `WAIT: spinning up`, `WAIT: turret aligning/searching`). `LIMELIGHT DOWN` is added when the Limelight sends nothing.
- **READY TO SHOOT** = spin motor within 100 RPM of its target and the turret locked, for 0.3 s in a row (if the Limelight is down or the turret is manual, only the speed counts: aim by eye). Once ready, it stays ready until the speed is off by more than 200 RPM. Gamepad 1 rumbles twice; the light turns steady green.
- **Light** (never flashes; it changes only after a new color has held for 0.3 s): green = READY TO SHOOT, yellow = aiming (aligning, or locked while the spin motor isn't at speed), red = searching, violet = turret by hand, off = no Limelight data for 2 s. Before Play: red / blue = the alliance picked.
- **Spin speed (auto RPM)**: 3800 RPM at 130 cm floor distance (along the floor, from under the Limelight lens to the spot on the floor right under the middle of the tag row), 6 RPM less for every whole cm closer and 6 more for every cm farther (`ShooterRpmTable`). Check the `Floor distance` line against a tape measure: if it reads long, the RPM comes out too high (fix the tag size in the Limelight's AprilTag pipeline). `!! SPIN TOO FAST` / `TOO SLOW` on the top line means the actual speed stayed 250 RPM off the target for 3 s: check `spinMotor`'s motor type in the Robot Configuration, and `SPIN_PIDF` in `ShooterRpmTable` (`USE_SPIN_PIDF = false` goes back to the hub's defaults).
- **If the robot creeps or drifts by itself** (also after you've driven and let go): look at the `Gamepad 1` and `Wheel power` lines. A stick resting up to about 0.38 off center is ignored and `Wheel power` says `braking`. If a stick reads more than that after you let go, the gamepad is worn out: use another one. If `Wheel power` says `braking` and the robot still moves, the drift is mechanical, not the code. The INIT screen also warns if a stick rests past 0.15 before Play.
- **Turret search**: with the auto's pose it looks toward the alliance's HIVE by odometry for 3 s, then sweeps its whole travel (about 9.5 s), and repeats. If the odometry look finds no tag twice in a row while the Limelight is sending data, it only sweeps from then on and the "Section" line says to check `SERVO_POS_FACING_FRONT` (Limelight Doctor, B). With no pose it just sweeps.

## If the Limelight is down
The spin motor still spins, at 3800 RPM: the speed for 130 cm floor distance, so shoot from about there. The turret keeps searching (toward the HIVE by odometry when the auto's pose is known, else sweeping). Aim the robot by eye. If `camServo` is missing from the Robot Configuration the TeleOp still drives and shoots (the Driver Hub says it is missing).

## Setting the flipper positions (Flipper Position Setup)
Run **Flipper Position Setup** (TeleOp list) once, and again whenever a flipper is rebuilt or a servo is changed. It saves the 4 positions (LEFT UP, LEFT DOWN, RIGHT UP, RIGHT DOWN) on the Control Hub. This TeleOp and every auto read them at INIT, so X flips the flippers to exactly those positions. No code change or deploy is needed, and deploying new code keeps them. Until all 4 are saved, the INIT screen says `!! ... flipper positions aren't saved` and the missing ones use the defaults in `Flippers.java`.

The Driver Hub shows the version at the top (`FLIPPER POSITION SETUP v3: X Y A B save`): if it says anything else, the robot has old code, so deploy again.

Nothing moves at INIT. At Play both flippers go to their UP position (the saved one, or the default), the same as every program does. Then follow the top line: LEFT UP, LEFT DOWN, RIGHT UP, RIGHT DOWN.

| Control (either gamepad) | Does |
|---|---|
| Left stick up / down | move the LEFT flipper (push a little for fine moves) |
| D-pad up / down | move the LEFT flipper slowly (for the last little bit) |
| Right stick up / down | move the RIGHT flipper |
| X | save where the LEFT flipper is as its **UP** |
| A | save where the LEFT flipper is as its **DOWN** |
| Y | save where the RIGHT flipper is as its **UP** |
| B | save where the RIGHT flipper is as its **DOWN** |
| LB / RB | test: both flippers to their UP / DOWN positions, the way the TeleOp and the autos move them |
| BACK, or both triggers (hold 1.5 s) | RESET EVERYTHING: erase all 4 saved positions (every program goes back to the defaults) and send the flippers back to the default UP |

Pushing a stick up makes the servo number go up; watch the flipper and push whichever way it needs. Each save is written right away (the `Last` line says `SAVED LEFT UP = 0.750`). Saving again just replaces that position. If a flipper's UP and DOWN come out the same, the `Last` line warns you: move the flipper, then save again.

Only the sticks, the D-pad and LB / RB change the number that gets saved: moving a flipper by hand doesn't count, because a servo can't report where it is.

**If a button seems to do nothing:** look at the `EVENT LOG` on the screen (also in the robot log, tag `FlipperSetup`). Every press is listed with what it did, for example `X pressed (gamepad 1)` then `-> SAVED LEFT UP = 0.750` or `-> NOT SAVED: ...`. The `Gamepad 1` and `Gamepad 2` lines show everything each gamepad sends right now. If a press isn't in the log and doesn't show on the `Gamepad` lines, the program never got it:
- Either gamepad works in this program. Check the gamepad is paired (press START + A, or START + B).
- On a **Logitech** gamepad with the **MODE** light on, the D-pad and the left stick are swapped. Press MODE so the light is off.
- If the numbers change but a flipper doesn't move: check the servo is plugged into the port the Robot Configuration says, and that it is in servo (not continuous) mode.
- `!! PROGRAM ERROR` on the screen: send that line to the programmers.

## Before a match / at the pit
Run **Limelight Doctor** (TeleOp list). Its top line says what is wrong: no Limelight in the configuration, nothing answering (cable / power / booting), wrong pipeline, data but no tags, or all OK. It also turns the turret (left stick) and spins the motor (Y) to test them alone.

## Testing the intake and spin motors
Run **Intake + Shooter Motor Test** (group Test) with the robot on a stand: A runs intakeLeft, B runs intakeRight, Y both, RB + A/B/Y backwards, X spin motor on/off. It uses this TeleOp's motor directions, so if a motor turns the wrong way there, flip it in `OBTeleOp_Consolidated.java`: the intake directions there are the only ones, every auto reads them.
