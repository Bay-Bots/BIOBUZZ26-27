# OB TeleOp Consolidated - controls

## INIT (before Play)
| Button (either gamepad) | Does |
|---|---|
| X | BLUE alliance (turret looks for tags 38-45) |
| B | RED alliance (tags 30-37) |

It starts on the alliance of the last auto. Until Play the light shows the alliance (red / blue). If an auto ran in the last 5 minutes, the odometry starts where the auto ended (the Driver Hub "Odometry" line says so).

## Gamepad 1 (driver) - same as before, plus the D-pad and Y
| Control | Does |
|---|---|
| Left stick | drive / strafe |
| Right stick | turn |
| B (hold) | fast mode |
| X | flippers up / down |
| RT (hold) | intake in |
| RB (hold) | intake out (wins over RT) |
| LT | spin motor ON |
| LB | spin motor OFF (it coasts down, no hard brake) |
| D-pad up / down | RPM trim +50 / -50 |
| D-pad left / right (hold) | turn the turret by hand (turret MANUAL, light violet) |
| Y | turret back to AUTO (Limelight lock) |

## Gamepad 2 (optional operator) - nothing here fights gamepad 1
| Control | Does |
|---|---|
| LT / LB | spin motor ON / OFF |
| A / B / Y | fixed RPM: NEAR 3400 / MID 3700 / FAR 4100 (`PRESET_RPM_*`) |
| X | back to auto RPM (from the Limelight distance), trim 0 |
| D-pad up / down | RPM trim +50 / -50 |
| Right stick left/right | turn the turret by hand |
| Right stick button | turret back to AUTO |

## Reading the robot
- **Top line of the Driver Hub**: `READY TO SHOOT` or what it waits for (`SPIN OFF: press LT`, `WAIT: spinning up`, `WAIT: turret aligning/searching`). `LIMELIGHT DOWN` is added when the Limelight sends nothing.
- **READY TO SHOOT** = spin motor within 100 RPM of its target and the turret locked (if the Limelight is down or the turret is manual, only the speed counts: aim by eye). Both gamepads rumble twice; the light flashes green/white.
- **Light**: flashing green/white ready, green locked, yellow aligning, red searching, violet turret by hand, off = no Limelight data. Before Play: red / blue = the alliance picked.
- **Turret search**: with the auto's pose it looks toward the alliance's HIVE by odometry for 3 s, then sweeps its whole travel (about 9.5 s), and repeats. If the odometry look finds no tag twice in a row while the Limelight is sending data, it only sweeps from then on and the "Section" line says to check `SERVO_POS_FACING_FRONT` (Limelight Doctor, B). With no pose it just sweeps.

## If the Limelight is down
The spin motor still spins (3700 RPM, or a preset) and the trim still works. The turret keeps searching (toward the HIVE by odometry when the auto's pose is known, else sweeping). Use gamepad 2 presets or the D-pad trim and aim the robot by eye. If `camServo` is missing from the Robot Configuration the TeleOp still drives and shoots (the Driver Hub says it is missing).

## Before a match / at the pit
Run **Limelight Doctor** (TeleOp list). Its top line says what is wrong: no Limelight in the configuration, nothing answering (cable / power / booting), wrong pipeline, data but no tags, or all OK. It also turns the turret (left stick) and spins the motor (Y) to test them alone.
