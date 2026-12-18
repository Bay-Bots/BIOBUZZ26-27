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
| X | flippers up / down (to the positions saved with Flipper Position Setup) |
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

## Setting the flipper positions (Flipper Position Setup)
Run **Flipper Position Setup** (TeleOp list) once, and again whenever a flipper is rebuilt or a servo is changed. It saves the 4 positions (LEFT UP, LEFT DOWN, RIGHT UP, RIGHT DOWN) on the Control Hub. This TeleOp and every auto read them at INIT, so X flips the flippers to exactly those positions. No code change or deploy is needed, and deploying new code keeps them. Until all 4 are saved, the INIT screen says `!! ... flipper positions aren't saved` and the missing ones use the defaults in `Flippers.java`.

Nothing moves until Play and a stick or X. The first time you move a flipper it goes to its UP position, then moves from there.

| Control (gamepad 1) | Does |
|---|---|
| Left stick up / down | move the LEFT flipper (push a little for fine moves) |
| Right stick up / down | move the RIGHT flipper |
| D-pad up / down | save where the LEFT flipper is as its UP / DOWN |
| Y / A | save where the RIGHT flipper is as its UP / DOWN |
| X | test: flip both to their other saved position (UP / DOWN), like X here |
| B (hold 1.5 s) | RESET EVERYTHING: forget all 4 saved positions (every program goes back to the defaults) and start the program over. The flippers don't move |

Each save is written right away (the `Last` line says `SAVED`). The top line says what to do next.

Only the sticks and X change the number that gets saved: moving a flipper by hand doesn't count, because a servo can't report where it is. A save that would make a flipper's UP and DOWN the same is refused. The `Sticks` line shows what the sticks read, so you can check they work.

## Before a match / at the pit
Run **Limelight Doctor** (TeleOp list). Its top line says what is wrong: no Limelight in the configuration, nothing answering (cable / power / booting), wrong pipeline, data but no tags, or all OK. It also turns the turret (left stick) and spins the motor (Y) to test them alone.
