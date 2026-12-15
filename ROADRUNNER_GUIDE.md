# Road Runner + MeepMeep guide

How to tune Road Runner on our mecanum robot (goBILDA Pinpoint + two 4-bar odometry pods), preview
paths with MeepMeep, and write autos with Road Runner.

**Read each step all the way through before doing it.** A step done halfway usually breaks the next
one. The full tuning takes a couple of hours.

Everything is done from the **REV Driver Hub** and gamepad 1: no laptop, FTC Dashboard or web pages.
Steps 1-3 and 9 are Road Runner's own tuning steps; steps 4-8 do the same jobs as its web pages and
Dashboard graphs, on the Driver Hub. Official docs: https://rr.brott.dev/docs/v1-0/tuning/

## What's in the project

`TeamCode/...` below means `TeamCode/src/main/java/org/firstinspires/ftc/teamcode`.

| File | What it's for |
|---|---|
| [`TeamCode/.../MecanumDrive.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/MecanumDrive.java) | Drive code and most tuning numbers (`Params` at the top) |
| [`TeamCode/.../PinpointLocalizer.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PinpointLocalizer.java) | Reads the Pinpoint. Pod positions and directions live here |
| [`TeamCode/.../tuning/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning) | Tuning op modes, set up for the Pinpoint and our two pods only (`TuningOpModes.java` lists them in order) |
| [`TeamCode/.../opmodes/autonomous/RoadRunnerExampleAuto.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/autonomous/RoadRunnerExampleAuto.java) | Template auto: a path plus the spin motor, intake and turret from OB TeleOp Consolidated |
| [`TeamCode/.../opmodes/autonomous/redAllianceAndWeAreBetterTeamSoYeah.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/autonomous/redAllianceAndWeAreBetterTeamSoYeah.java) | `redAllianceAndWeAreBetterTeamSoYeah`: shoots, checks which tags the Limelight sees (only shown on the Driver Hub), splines across the field under the center structure, picks up, shoots again if it sees the AprilTags, and drives to a third spot, in field coordinates. It only feeds the spin motor while the turret is locked on and the motor is up to speed. The turret runs the TeleOp's own aiming code the whole time |
| [`TeamCode/.../opmodes/TagLockAndAutoRpm.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/TagLockAndAutoRpm.java) | The turret tag lock and auto RPM: the ONE copy that OB TeleOp Consolidated, the autos and the Limelight test TeleOps all run. Change a setting there and it changes everywhere |
| [`MeepMeepTesting/`](MeepMeepTesting/src/main/java/com/example/meepmeeptesting/MeepMeepTesting.java) | Path previewer that runs on your laptop |
| [`TeamCode/.../opmodes/coordinatePointsGet.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/coordinatePointsGet.java) | Push or drive the robot to a spot; the Driver Hub shows that spot in MeepMeep coordinates |

We use the official Road Runner 1.0 libraries: `road-runner-ftc 0.1.25`, `core`/`actions 1.0.1`, and
FTC Dashboard `0.4.16` (see `TeamCode/build.gradle`).

---

## 1. Before tuning

### Robot configuration

Names in the robot configuration (Driver Station > Configure Robot) must match exactly. These are the
names our other op modes already use:

| Device | Config name |
|---|---|
| Drive motors | `motorFrontLeft`, `motorFrontRight`, `motorBackLeft`, `motorBackRight` |
| Pinpoint (I2C bus, type **goBILDA® Pinpoint Odometry Computer**) | `pinpoint` |
| Autos: spin motor, intake motors, turret servo, Limelight, light | `spinMotor`, `intakeLeft`, `intakeRight`, `camServo`, `limelight`, `rgbLight` (optional), the same as OB TeleOp Consolidated |

### Hardware checklist

- Pinpoint mounted flat, **sticker and ports facing up**.
- Forward-rolling pod (parallel) in the Pinpoint's **X** port. Sideways-rolling pod (perpendicular) in **Y**.
- Hub firmware 1.8.2 or newer (Road Runner stops with an error otherwise; update with the REV Hardware Client).
- A charged battery, and a few tiles of open floor.
- **Keep the robot still when you press INIT.** The Pinpoint recalibrates its gyro at INIT.

### Which end is the front?

**Road Runner's front is the end with `motorFrontLeft` and `motorFrontRight`.** Every Road Runner
"forward", path, and +x uses that end.

Our TeleOps (OB TeleOp Consolidated, and `RobotStructure`, which it copies) drive with the *other* end
as forward. That's OK, the two don't have to match. Just remember that in the Road Runner test op modes,
pushing the stick forward drives toward the `motorFront` end, and that "forward" in a Road Runner path is
the TeleOp's back. If you'd rather make Road Runner's front match TeleOp, do
[Flip Road Runner's front](#flip-road-runners-front-optional) **before** tuning.

---

## 2. Tuning, step by step

How it works:

- **Everything runs on the REV Driver Hub with gamepad 1.** No laptop, FTC Dashboard or web pages.
  Connect gamepad 1 by pressing **Start + A**.
- The tuning op modes are in the **TeleOp** list, group `RR Tuning`, numbered in the order you run
  them: `1 Motor Directions`, `2 Pod Directions`, `2b Localization Test`, `3 Push Test`,
  `4 Forward Ramp`, `5 Lateral Ramp`, `6 Angular Ramp`, `7 Feedforward Tuner`, `8 Feedback Tuner`,
  `9 Spline Test`.
- They're set up for exactly our hardware: the goBILDA Pinpoint with two goBILDA 4-bar pods.
- Steps 4-6 finish by showing the numbers to type in, and which file they go in. Steps 7-8 change
  numbers with the gamepad while the robot drives; those changes are **lost when the robot restarts**,
  so write them down.
- The numbers go in `Params` in `MecanumDrive.java` and `Params` in `PinpointLocalizer.java`. After
  editing, deploy again (run menu on **TeamCode**, then ▶).
- **Keep the robot still when you press INIT.** The Pinpoint recalibrates its gyro then.

### Step 1: `1 Motor Directions` (motor names and directions)

Put the robot on a box so the wheels are off the ground. Press START, then hold each button:

| Button (Xbox / PlayStation) | Wheel that should spin |
|---|---|
| X / ▢ | front left |
| Y / Δ | front right |
| B / ○ | back right |
| A / ✕ | back left |

"Front" is Road Runner's front (the `motorFront` end). Each wheel must spin **forward**, the way it
turns when the robot drives toward the front.

- **Wrong wheel spins:** the config names don't match where the motors really are. Fix the names in the
  robot configuration.
- **Right wheel, wrong direction:** in the `MecanumDrive` constructor, flip that motor's
  `setDirection(...)` (`REVERSE` <-> `FORWARD`).

### Step 2: `2 Pod Directions` (pod directions)

Robot on the floor. Press START and push the robot by hand. ("Dead wheels" on the screen = your pods.)

- Push it **forward**: the number under "Parallel Dead Wheels" must go **up**.
- Push it **left**: the number under "Perpendicular Dead Wheels" must go **up**.

If one goes down, flip it in `PinpointLocalizer.java`: `initialParDirection` is the forward pod,
`initialPerpDirection` the sideways pod (`FORWARD` <-> `REVERSED`). If a number doesn't change at all,
check that pod's cable and the X/Y ports.

**Then run `2b Localization Test`** and drive with gamepad 1 (left stick drives, right stick turns).
Pushing the stick forward drives toward the `motorFront` end, the opposite of TeleOp. On the screen:

- Drive forward: `x` goes up.
- Strafe left: `y` goes up.
- Turn left (counter-clockwise): `heading (deg)` goes up. If it goes down, the Pinpoint is probably
  mounted upside down.

### Step 3: `3 Push Test` (check `inPerTick`)

`inPerTick` already holds the goBILDA 4-bar pod's spec value (0.0019790), so this step is only a check.

Line the robot up with a tile seam, press START, and push it straight forward **96 inches (4 tiles)**.
The motors are unlocked so the wheels roll freely. Read "ticks traveled".

- Expect about **48,500 ticks** for 96 inches.
- Within about 1%: keep the spec value.
- About **32,300 ticks** instead: your pods are goBILDA **swingarm** pods, not 4-bar pods. Set
  `inPerTick = 0.0029684340` in `MecanumDrive`. Step 6 re-measures the pod positions, so nothing else
  needs changing.
- Anything else way off: check the pod cables and the X/Y ports.

### Step 4: `4 Forward Ramp` (`kS`, `kV`)

Point the robot at **8 ft of clear floor**. Press START: it drives forward, getting faster, and stops by
itself after 66 inches (B stops it early). The Driver Hub then shows `kS` and `kV`. Type them into
`MecanumDrive` and deploy.

The screen also shows a fit quality. "good" or "OK" is fine; "poor" means run it again (flat floor,
charged battery).

### Step 5: `5 Lateral Ramp` (`lateralInPerTick`)

Same idea, but the robot **strafes left**, so clear 8 ft on its left. It needs step 4's numbers in the
code. Type the `lateralInPerTick` it shows into `MecanumDrive` and deploy.

### Step 6: `6 Angular Ramp` (`trackWidthTicks` and pod positions)

Clear 3 ft all around the robot. It spins left, faster and faster, for 6 seconds. The Driver Hub then
shows:

- `trackWidthTicks` for `MecanumDrive`.
- `parYTicks` and `perpXTicks` for `PinpointLocalizer`.
- A check line: the track width in inches (about the distance between the left and right wheels), and
  where each pod is.

The starting values came from the team's January measurements: `parYTicks = -3123.4` (forward pod
157 mm right of center) and `perpXTicks = 298.4` (sideways pod 15 mm in front). The new values should
be close.

**Check:** deploy, run `2b Localization Test`, and spin the robot in place a few times. `x` and `y`
should stay within an inch or two of where they started.

Two differences from Road Runner's angular-ramp web page, on purpose:

- The pod positions come out in the Pinpoint's own convention (left of center = positive). The web
  page's forward-pod number has the opposite sign, so pasting it into `PinpointLocalizer` would put the
  pod on the wrong side.
- The track width is not doubled. The web page doubles it for mecanum robots with odometry pods, which
  is twice what Road Runner's mecanum math uses (its drive-encoder page doesn't double).

### Step 7: `7 Feedforward Tuner` (`kA`, and fine-tuning `kV`)

The robot drives forward and back **48 inches** at up to **30 in/s**, over and over, so clear about 6 ft.
(That's slower than real paths on purpose; `MAX_SPEED` and `DISTANCE` at the top of
`FeedforwardTuner.java` change it. The `kV` and `kA` you find still work at full speed.) After each trip,
the screen says how far the robot's speed was from the plan, and what to press:

- **Speeding up** off: D-pad **UP** / **DOWN** raises or lowers `kA`.
- **Top speed** off: D-pad **RIGHT** / **LEFT** raises or lowers `kV`.
- Keep going until both lines say OK.
- To stay under control, the robot holds its heading and stays on its line while it drives (only its
  forward speed is left uncorrected, since that's what this step measures). Between trips it only
  straightens up. Each trip is planned from wherever the robot is to the correct end, so a "back"
  trip always drives back.
- After each trip the screen also shows "planned X in, Pinpoint measured Y in". If the robot clearly
  went a different distance than the Pinpoint says (check with a tape measure), redo step 3.
- It stops and says why if it gets more than 8 in off its line, turns more than 20 degrees, rolls more
  than 10 in past either end, or if the Pinpoint stops reporting or doesn't see the robot move the
  right way. Press **B** to straighten up and keep going. Rolling past the end means it's faster
  than planned: press D-pad **LEFT** (less `kV`) a few times first.
- Press **Y** any time to pause and drive by hand; press **B** to keep going.

Write the final `kV` and `kA` into `MecanumDrive`.

### Step 8: `8 Feedback Tuner` (correction gains)

The robot drives the same 48 inches back and forth at up to 30 in/s (clear about 6 ft), now correcting
itself. (`MAX_SPEED` and `DISTANCE` at the top of `ManualFeedbackTuner.java` change it.)

- If all three gains are still 0, they start at 2 so the robot is under control from the first trip.
- D-pad **UP/DOWN** picks `axialGain` (front/back), `lateralGain` (sideways) or `headingGain`
  (rotation). D-pad **RIGHT/LEFT** raises or lowers it by 0.5.
- Raise each one until the robot corrects quickly without shaking. After each trip the screen shows how
  far it ended from the start and how much it drifted.
- Push and twist the robot while it runs to check that it recovers.
- If it gets more than 8 in off its line or past either end, it stops and the screen says why. Lower
  the gain you raised last if it was shaking (the D-pad still works), then press **B**: it drives
  itself back to the start and keeps going.
- Leave the three `...VelGain` values at 0.

Write the final gains into `MecanumDrive`.

### Step 9: `9 Spline Test` (final check)

The robot drives a curve to (30, 30), then to (0, 60). It needs about 4 ft of room ahead and 6 ft to the
left. It should end **60 inches to the left of where it started, facing the opposite way**, and the
screen shows where it thinks it ended. If both match, tuning is done.

### Step 10: `RR Example Auto`

This one is in the **Autonomous** list. Clear about 5 ft in front of the robot and 4 ft to its left. It
drives, launches, picks up with the intake, launches again, and parks with a curve. It uses only what OB
TeleOp Consolidated uses. From START to the end, the turret aims at the tags and the spin motor picks its
speed from the tag distance, like the TeleOp. To launch, it waits until the spin motor is up to speed and
the turret is locked on, then runs the intake to feed it, like pressing LT and then holding RT. It launches anything that's loaded, so run it empty or aimed
somewhere safe. Telemetry shows where it thinks it ended. Check that with a tape measure.

**After any big robot change** (weight added or removed, new motors or wheels, pods moved), redo the
steps the change affects.

---

## 3. MeepMeep: preview paths on your laptop

MeepMeep draws a path and plays it, so you can plan an auto without the robot.

1. Open the project in Android Studio and let Gradle sync.
2. In the run menu at the top (where it says **TeamCode**), choose **MeepMeep**, then click ▶. The first
   run downloads MeepMeep, so you need internet.
3. A window plays the path from `MeepMeepTesting.java` on a loop.
   - Drag the bar at the bottom to scrub.
   - Hover over the field and press **C** to copy that spot's `x, y` (inches).
4. Change the path, run again, repeat.
5. **Switch the run menu back to TeamCode before deploying to the robot.**

No **MeepMeep** in the menu? Use *File > Sync Project with Gradle Files*. Or open `MeepMeepTesting.java`
and click the green ▶ next to `public static void main`.

**Moving a path to the robot:** the code between `PATH START` and `PATH END` is identical in
`MeepMeepTesting.java` and `redAllianceAndWeAreBetterTeamSoYeah.java`, so copy it straight across.
In MeepMeep, `spin` and `intake` are stand-ins that only take time, for paths that use them like
`RoadRunnerExampleAuto.java`'s. The `SleepAction`s after `PATH END` stand in for the auto's shooting,
intake and Limelight steps (about how long each takes on the robot).

**After tuning:** update `setConstraints(...)` in `MeepMeepTesting.java` with `maxWheelVel`,
`maxProfileAccel`, `maxAngVel`, `maxAngAccel`, and the track width in inches
(`trackWidthTicks` × `inPerTick`). Then the preview's timing roughly matches the robot.

The background is the BIOBUZZ field picture in `MeepMeepTesting/src/main/resources/biobuzz-field.png`.
MeepMeep stretches it over the whole field: (0, 0) is the center and the walls are at -72 and +72 inches.
To use a different picture, replace that file with another square picture of the whole field.
MeepMeep shows `redAllianceAndWeAreBetterTeamSoYeah`'s paths, which use field coordinates. The
example auto's path is start-relative instead: to preview it, paste it in and set `START_POSE` to `(0, 0, 0)`.

### Get coordinates from the real robot: `coordinatePointsGet`

Move the robot to a spot and the Driver Hub shows that spot in MeepMeep coordinates, measured by the
Pinpoint. Use it to find the points for a path (shooting spot, pickup, park) without a tape measure.

1. Put the robot on its start spot, facing the way it starts in MeepMeep.
2. Run **coordinatePointsGet** (TeleOp list, group `Road Runner`). Keep the robot still when you press
   INIT, then press START.
3. Move the robot to a spot you want, either way:
   - **Push it by hand.** The wheels roll freely, like in step 3. Don't lift it: the pods only count
     while they touch the floor.
   - **Drive it with gamepad 1**, at half speed: left stick drives, right stick turns. Like in `2b`,
     stick forward drives toward the `motorFront` end, the opposite of TeleOp.
4. The screen shows `x`, `y` and `heading`, and the same spot as code, ready for a path:
   `new Vector2d(24.0, 12.0)` and `new Pose2d(24.0, 12.0, Math.toRadians(90.0))`.
   **A** (✕) saves the spot to a numbered list on the screen; **B** (○) deletes the last one.
5. Type the points into the path in `MeepMeepTesting.java`, check it in MeepMeep, then copy the path to
   the auto as usual.

The numbers count from `START_POSE` at the top of `coordinatePointsGet.java`. It's
`redAllianceAndWeAreBetterTeamSoYeah`'s start spot, `(62.3, -11.6, 0)`, so start the robot there,
facing +x, and the numbers are field coordinates. (With `(0, 0, 0)`, (0, 0) would be wherever the robot was at INIT and +x the way it faced.)
**Keep `START_POSE` the same in `coordinatePointsGet.java`, `MeepMeepTesting.java` and your auto**, or
the points end up in the wrong place. If the robot gets lifted or knocked around, put it back on the
start spot and run it again. If the screen says the Pinpoint isn't `READY`, the numbers stop updating:
check the pod cables.

---

## 4. Writing autos with Road Runner

**Units and directions:** inches; angles in radians (`Math.toRadians(90)`). +x is forward, +y is left,
and angles go counter-clockwise.

The pattern (see `RoadRunnerExampleAuto.java` for the full version):

```java
MecanumDrive drive = new MecanumDrive(hardwareMap, START_POSE);

Action path = drive.actionBuilder(START_POSE)   // build BEFORE waitForStart()
        .afterTime(0, spin.start())             // spin motor on, keep driving
        .lineToX(24)
        .stopAndAdd(spin.waitUntilAtSpeed())
        .stopAndAdd(intake.feed())               // launch: the intake feeds the spin motor
        .strafeTo(new Vector2d(24, 24))
        .build();

waitForStart();
Actions.runBlocking(path);
```

### Path commands

| Command | What the robot does |
|---|---|
| `.strafeTo(new Vector2d(x, y))` | Straight line to the point, without turning |
| `.strafeToLinearHeading(new Vector2d(x, y), heading)` | Straight line to the point, turning to `heading` on the way |
| `.lineToX(x)` / `.lineToY(y)` | Keep going in the direction it's already moving until x (or y) is reached |
| `.splineTo(new Vector2d(x, y), dir)` | Smooth curve to the point, facing the way it drives, arriving moving in direction `dir` |
| `.splineToLinearHeading(new Pose2d(x, y, heading), dir)` | Smooth curve, turning to `heading` |
| `.splineToSplineHeading(new Pose2d(x, y, heading), dir)` | Same, but it starts and stops turning smoothly, so the robot can keep moving into the next spline |
| `.splineToConstantHeading(new Vector2d(x, y), dir)` | Smooth curve without turning (mecanum only) |
| `.turn(Math.toRadians(90))` / `.turnTo(heading)` | Turn in place (by an amount / to a heading) |
| `.setTangent(dir)` | Which direction to start moving for the next curve |
| `.setReversed(true)` | Drive the next curves backwards |
| `.waitSeconds(s)` | Stop and wait |
| `.stopAndAdd(action)` | Stop, run the action, wait for it to finish |
| `.afterTime(s, action)` | Start the action `s` seconds into the next move, without stopping |
| `.afterDisp(in, action)` | Start the action after driving `in` inches of the next move |
| `.build()` | Finish; gives you one `Action` |

Slow one piece down: `.strafeTo(new Vector2d(30, 36), new TranslationalVelConstraint(10))` (10 in/s).

### Mechanisms are Actions too

| Action | Use |
|---|---|
| `new InstantAction(() -> servo.setPosition(0.5))` | Do something once |
| `new SleepAction(0.5)` | Wait 0.5 s |
| `new SequentialAction(a, b, c)` | One after another |
| `new ParallelAction(a, b)` | At the same time; done when all are done |
| A class that `implements Action` | Anything that takes time: `run()` returns `true` to keep going, `false` when done |

**Never call `sleep()` or loop with `while` inside an Action.** It freezes everything, including path
following. `WaitUntilAtSpeed` in the example auto shows the right way.

### Common mistakes

- `lineToX`/`lineToY` keep going in the direction the robot is *already moving*. They do not aim at a
  point. To go to a point, use `strafeTo`.
- A spline starts out moving in the direction of the previous move. Put `.setTangent(...)` before it to choose.
- Every `actionBuilder(pose)` must start where the robot really is. One long chain, like the example,
  avoids that mistake.
- Build paths before `waitForStart()`, not after.

### Field coordinates (when you're ready)

The example uses `(0, 0, 0)` = "wherever the robot starts". For real autos, measure everything from the
**field center**: the field runs from -72 to +72 inches on each axis, and tiles are 24 inches. Check the
game manual for which way +x and +y point this season. Set `START_POSE` to where you place the robot
(same value in MeepMeep, the auto and `coordinatePointsGet`), and every path then shares one map of the
field. `coordinatePointsGet` then shows field coordinates too. `redAllianceAndWeAreBetterTeamSoYeah`
works this way.

---

## 5. Troubleshooting

| Problem | Likely cause |
|---|---|
| Error at INIT: can't find `pinpoint` / a motor | Config name doesn't match (section 1) |
| Can't find `pinpoint`, but the name is right | In Configure Robot, set its type to **goBILDA® Pinpoint Odometry Computer** (the old Road Runner fork had its own Pinpoint type, which is gone) |
| Error about outdated firmware | Update the hub firmware to 1.8.2 or newer |
| Robot doesn't move in Steps 7-10 or the example auto | `kS`/`kV` still 0 (Step 4 not done) |
| A step stops right away with "Not tuned yet" | Do the earlier steps first (`kV` from Step 4, `trackWidthTicks` from Step 6) and deploy |
| A step ends with "PROBLEM: ..." | Do what it says, then run the step again. Nothing was measured |
| "Fit quality" says poor | Run the step again on a flat floor with a charged battery |
| `x` goes down when pushing forward | Flip `initialParDirection` (Step 2) |
| `y` goes down when pushing left | Flip `initialPerpDirection` (Step 2) |
| Heading goes the wrong way | Pinpoint mounted upside down |
| In `2b`, `x`/`y` change a lot while spinning in place | Pod positions off: redo Step 6. Still bad: flip the sign of `parYTicks` |
| Robot shakes or wobbles at the end of a path | A gain is too high (Step 8) |
| Paths consistently too short or too long | `inPerTick` (Step 3) or `kV` (Steps 4 and 7) |
| Turns too far or not far enough | `trackWidthTicks` (Step 6) |
| Step 9 ends far off, heading short of 180 | Check the three gains aren't 0 (Step 8). Then scale `trackWidthTicks` by 180 ÷ the heading it ends at (139 → ×1.3) |
| Driver Hub: `Limelight: NO DATA for ... s` | The Limelight lost power or its USB link. Plug it into the Control Hub's **USB 3.0** (blue) port with a short, good cable, strain-relieved, with slack for the turret to turn 180° each way. Check the battery and power wiring. It picks up again by itself when the Limelight is back (it takes a little while to boot): **don't scan the configuration again** |
| Scanning the Limelight into the configuration deletes the motors and servos | A scan keeps only what it finds at that moment, so scanning while the hubs are still restarting after a re-plug drops them. You don't need to scan: `TagLockAndAutoRpm` reaches the Limelight at `172.29.0.1` even when it's missing from the configuration. If you scan anyway: **Edit** the active configuration (not New), wait until the robot has finished restarting, check that the hub still lists every motor and servo before you Save, and Cancel if it doesn't |

Still stuck? Take a photo of the Driver Hub screen and ask in the FTC Discord's Road Runner channel,
with a link to this code.

---

## Flip Road Runner's front (optional)

Only do this if you want Road Runner's front to be the `motorBack` end, to match TeleOp. Do it before
tuning, then do every tuning step.

In the `MecanumDrive` constructor:

```java
leftFront = hardwareMap.get(DcMotorEx.class, "motorBackRight");
leftBack = hardwareMap.get(DcMotorEx.class, "motorFrontRight");
rightBack = hardwareMap.get(DcMotorEx.class, "motorFrontLeft");
rightFront = hardwareMap.get(DcMotorEx.class, "motorBackLeft");
// ...
leftFront.setDirection(DcMotorSimple.Direction.REVERSE);  // motorBackRight
leftBack.setDirection(DcMotorSimple.Direction.REVERSE);   // motorFrontRight
rightBack.setDirection(DcMotorSimple.Direction.FORWARD);  // motorFrontLeft
rightFront.setDirection(DcMotorSimple.Direction.FORWARD); // motorBackLeft
```

In `PinpointLocalizer`, flip both pod directions (`initialParDirection = FORWARD`,
`initialPerpDirection = REVERSED`) and the signs of the starting pod positions
(`parYTicks = 3123.4`, `perpXTicks = -298.4`). Then confirm everything with Steps 1 and 2.

---

## If you update the FTC SDK

This project is on FTC SDK **10.2**, which has no built-in Pinpoint driver, so we use our own copy
(`TeamCode/.../GoBildaPinpointDriver.java`). SDK 10.3 and newer include the driver, and two drivers would
clash. If you update the SDK:

1. Delete `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/GoBildaPinpointDriver.java`, and the
   unused stray copy `TeamCode/GoBildaPinpointDriver.java`.
2. Wherever the build complains (`PinpointLocalizer`, `tuning/TuningOpModes`, `botAutonomous*`,
   `PinpointPrintOnly`), import `com.qualcomm.hardware.gobilda.GoBildaPinpointDriver` instead.
3. Re-check the Pinpoint in the robot configuration.

Road Runner FTC 0.1.25 needs SDK 10.0 or newer. It hasn't been tested on this robot with SDK 11 or 12.

---

## What changed on this branch

- **Road Runner:** replaced the old community fork (j5155's localization quickstart, no longer
  maintained) with the official Road Runner quickstart files and libraries. Pinpoint support now comes
  from the official `PinpointLocalizer`.
- **Tuning numbers reset:** the old `MecanumDrive` numbers were from another team's robot. Everything now
  starts at the official defaults, except `inPerTick` (pod spec) and the pod positions and directions
  (from the team's January setup).
- **Removed** the old fork's drive classes and tuners (`AbsoluteLocalizerDrive`, `PinpointDrive`,
  `SparkFunOTOSDrive`, `OctoQuadDrive`, ...). Nothing else used them, and they only worked with the old fork.
- **Tuning runs on the REV Driver Hub:** steps 4-8 are our own op modes. They do the math of Road
  Runner's tuning web pages on the robot (`tuning/RampMath.java`) and use the gamepad instead of FTC
  Dashboard. See Step 6 for the two deliberate differences from the web page.
- **Tuning programs are Pinpoint-only:** they're set up for our goBILDA Pinpoint and two 4-bar pods and
  numbered in tuning order. Removed the quickstart's code for hardware we don't have: OTOS, two/three
  separate pod encoders, drive-motor-encoder tracking (and the Control Hub IMU it used), and tank drive.
- **Added** MeepMeep (`MeepMeepTesting/`, plus the `MeepMeep` run configuration in `.run/`), the example
  auto, and this guide.
- **Restored `opmodes/ShooterRpmTable.java`.** It was deleted on Dec 1, but
  `LimelightTagLockAutoRpm.java` still uses it, so the project didn't compile. If you meant to remove
  auto-RPM, delete `LimelightTagLockAutoRpm.java` too and the build will still work.
- **One turret program for everything:** `opmodes/TagLockAndAutoRpm.java` is now the only copy of the
  turret tag lock and auto RPM. OB TeleOp Consolidated, both autos and both Limelight test TeleOps run it.
  The turret starts 180° of turret from servo 0 and turns 180° each way. It aims at the middle of the Cell
  using the official BIOBUZZ tag positions. The autos only feed while it's locked on and up to speed, and
  nothing waits for the Limelight.
