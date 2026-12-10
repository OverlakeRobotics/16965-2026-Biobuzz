This is the repository for team 16965 for the 2026-2027 FTC season BIOBUZZ. All of the team's code is in /TeamCode, split by category in subfolders.

The game manual is `compmanual.pdf` in the repo root. Read it for the game rules, arena element dimensions and locations, and any numbers the code has to match.

## Build

```
export JAVA_HOME="/Applications/Android Studio.app/Contents/jbr/Contents/Home"
./gradlew :TeamCode:compileDebugJavaWithJavac -q
```

## Robot configuration (on the Control Hub)

The port configuration lives on the Control Hub, not in this repo, and is reached with `adb` (`~/Library/Android/sdk/platform-tools/adb`).

- Connect: USB-C to the hub's USB-C port, battery on. `adb devices -l` should list `model:Control_Hub_v1_0`. If the Mac sees no USB device at all, the cable is power-only; swap it. Over Wi-Fi instead: join the hub's network, then `adb connect 192.168.43.1:5555`.
- Configs are the XML files in `/sdcard/FIRST/`. Ours is `test.xml`. Which config is active can't be read over adb (the app's settings are private); check on the Driver Station.
- Read: `adb shell 'cat /sdcard/FIRST/test.xml'`. Compare every name `RobotHardware` asks for against it.
- Keep it in step with the code: whenever code adds, renames or removes a motor, servo or other Control/Expansion Hub device (any name `RobotHardware` asks for), update this config to match and push it to the robot in the same task. Ask which hub and port a new device is plugged into if it isn't known; never guess a port. If the hub isn't connected, say the config still needs the change.
- Write: pull a backup (`adb pull /sdcard/FIRST/test.xml <backup>`), edit a local copy, `adb push` it back, then read it again to check. Tags used: `goBILDA5202SeriesMotor`, `Servo`, `ContinuousRotationServo`, `goBILDAPinpoint`. Ports: motors 0–3, servos 0–5 on each hub.
- Code goes to the robot over the same USB connection: `./gradlew :TeamCode:installDebug` (with `JAVA_HOME` set as in Build).
- The app only reads the file when the config loads: after a push, restart the robot from the Driver Station (or re-activate the config in Configure Robot) before testing.

## TeamCode layout

All Java is under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. Saved Path Planner routes (JSON) live in `TeamCode/src/main/assets/pathJsons/`: this season's in `biobuzz/`, last season's in `decode/`. Red routes are the blue ones rotated 180° (`forAlliance`).

### `code/`: current robot code (this season)
- `RobotHardware`: the ONLY place that touches `hardwareMap`. Builds the two shooters (`pollen` = flywheelP/hoodP, `nectar` = flywheelN/hoodN), the `blocker` (ONE servo, `blockerP` on the pollen side, linked mechanically to the nectar side's blocker), their turrets (`pollenTurret` = CR servos `turretPL` + `turretPR`, `nectarTurret` = CR servos `turretNL` + `turretNR`, two per turret on the left and right of its ring, same direction (CAD: both shafts up, same belt); each turret's REV Through Bore encoder is plugged into the encoder connector of the `intake` (pollen) or `transfer` (nectar) motor, which don't use their own), the `intake` (intake + transfer motors), the `flower` (servos `flowerL` and `flowerR`, R reversed), and (via `createDrivetrain()`) the TeleOp odometry drivetrain with the Pinpoint. Flywheel PIDF (`pollenPIDF`, `nectarPIDF`) is tunable in FTC Dashboard. `zeroTurrets()` resets both turret encoders (turrets must point straight forward). `shootersReady()` is THE shooting rule: both turrets on target, both flywheels at speed, both hoods at angle.
- PARTS NOT ON THE ROBOT YET ARE COMMENTED OUT, each with its own marker: `// NECTAR:` (nectar shooter and turret; `shootersReady()` checks pollen only), `// HOOD:` (the pollen hood servo; `Shooter` still tracks the angle it would be at), `// FLOWER:`, `// LIMELIGHT:` (the whole `BallCounter` class is commented out). `RobotTester` also has driving commented out (`// DRIVE:`) until the Pinpoint and drive motors are in the config. When a part goes on the robot, search for its marker, uncomment those lines and add it to the config.
- `FieldMap`: field and robot dimensions, the obstacles (two HIVE base bars, four FLOWERS, the walls), the CELL aim point (`cellAimX/Y`, dashboard-tunable), `TargetSide` LEFT/RIGHT, `forAlliance()` (blue → red, 180° rotation), and `routeTo()` (Dijkstra route around the obstacles for Start + Back).
- `ShotTable`: one table per shooter, `POLLEN` and `NECTAR`. Each spot is where that shooter's TURRET axis was (x, y), the turret aim offset (degrees turned from straight at the CELL, CCW positive, same sign on the RIGHT side), the flywheel velocity and the hood angle in degrees. `at(table, turretPosition, isRed)` interpolates each setting by position (inverse-distance-squared; exact on a spot), so each shooter is set for wherever its turret is. Distance to the CELL alone wasn't enough: spots the same distance away needed different settings. ALL values are estimates for the turret shooters (see the TODO above `POLLEN`: the old fixed-shooter tuned spots moved to pollen's exit, plus a velocity/hood fit against distance); tune with ShotTuner. Copy a row from each shooter's ShotTuner "entry" line (already converted to the table quadrant from either side). Written for ONE quadrant (blue, LEFT, +X +Y) and mirrored to the other three by `toTableQuadrant`.
- `parts/`: mechanisms. `Shooter` (one flywheel + hood, velocity PIDF, at-speed and hood-at-angle checks, hood angle ↔ servo conversion), `Turret` (two CR servos at the same power + belt + Through Bore encoder: angle from encoder ticks and belt ratio, PD + static-friction control toward a target, `minAngle`/`maxAngle` reach (±170°, wires), on-target check, the axis offset from the robot center; `aimAt` (or `turn`, fixed power for testing) must run every loop), `Intake` (intake + transfer, always together, run without encoder), `Flower` (two servos moving together, open/closed), `Blocker` (the one blocker servo, open/closed).
- `helpers/`: shared logic. `AutoAimer` (active CELL, each turret's field position, turret angle = straight at the CELL from the turret's axis + the ShotTable aim offset, `aim()` sets both turrets, flywheels and hoods from each turret's ShotTable settings, `getTablePosition()` for ShotTuner, `getShootingHeading()` = keep the heading unless the CELL is behind the robot out of the turrets' reach), `BaseTeleOp` (all competition TeleOp logic; subclasses only pick alliance and field/robot-centric), `BaseAuto` (follows a Path Planner route with Pedro Pathing and runs route tags; aims the turrets/shooters every loop; stores `lastPose` for TeleOp), `BallCounter` (how many POLLEN and NECTAR the robot holds: in and out through the intake from the Limelight's running totals, out through a shooter from a change in that flywheel's current while the blocker is open or just closed; `shotCurrentChange` and `shotWindowSeconds` are SAMPLE values, not calibrated; counts are static so TeleOp carries on from Auto; preloads aren't counted yet; `update()` every loop after the blocker and intake are set).
- Ball camera: a Limelight 3A looking down on the intake (config name `limelight`). Counting runs ON the camera, in the Python script in pipeline 0. The script, its tuning notes, test tools and recorded frames are in `scratch/` (not in git): `scratch/ball_counter_snapscript.py` is the copy on the camera. It sends `llpython` [0] frame number, [1]/[2] pollen in/out, [3]/[4] red in/out, [5]/[6] blue in/out, and reads `llrobot` [0] intake direction (+1 in, −1 reversing, 0 stopped). `Limelight3A.updatePythonInputs` is a blocking web request, so `BallCounter` sends the direction only when it changes. With the camera plugged into a computer by USB it is at `172.29.0.1`: API on port 5807 (`/upload-python?index=0` with the script as the body), stream on 5800, web UI on 5801.
- `opmodes/`: `ShotTuner` (red; drives exactly like the old `ManualTestTeleOp` it replaced: plain robot-centric velocity drive, NOT a `BaseTeleOp` subclass, so no `positionP` and no Y or Start + Back. Turrets auto-aim at the CELL plus each one's aim offset; D-pad sets velocity/hood by hand, bumpers trim the aim offset (LB left/CCW, RB right), A switches pollen/nectar, B toggles intake, hold X reverses it, blocker always open; zeroes the turrets at init; telemetry is position/heading, CELL, D-pad mode, per shooter the ShotTable entry to copy and velocity/hood/turret, controls), `RobotTester` (everything by hand, pollen only, nothing automatic: sticks drive robot-centric, D-pad left/right turn the pollen turret at `turretPower` (left = CCW), D-pad up/down flywheel speed ±`flywheelStep`, RB/LB hood angle ±`hoodStep`, hold RT opens the blocker and feeds without waiting for ready, B/A/X intake/reverse/flower as in TeleOp; zeroes the turret at init), `MotorTester`, `TempDrive` (TEMPORARY: robot-centric drive + one intake motor, without `RobotHardware`, for a robot with only those configured), `PathPlanner` (runs whatever route is uploaded live through `PathServer`).
- `opmodes/TeleOps/`: `Red`/`Blue` × `Field`/`Robot`-centric TeleOps, each a tiny subclass of `BaseTeleOp`.
- `opmodes/Autos/`: `Red`/`Blue` × `Main` (shoot RIGHT from its corner, GARDEN pickup, shoot RIGHT again, then twice: pick up from a FLOWER and shoot LEFT from its corner; park. Written for the fixed shooters, not run on the turret robot yet) / `BothCells` (shoot RIGHT, GARDEN pickup, shoot LEFT, park) / `OneCell` (shoot RIGHT twice, park) / `DelayedShot` (start on the +X wall at (63, 40), clear of the FLOWER, wait 17 s, shoot LEFT, park) Autos, each a tiny subclass of `BaseAuto` pointing at its `pathJsons/biobuzz/` route. Route tags: `velocity`, `pause`, `timeout` (give up a move that ends against a wall or FLOWER after that many seconds), `intake`, `flower` (> 0 open, 0 closed; commented out with `// FLOWER:`), `shoot`, `startShoot`/`endShoot`. No `autoAim`: the turrets always aim, and the tag is ignored in the routes that still have it (`Main`, `OneCellCornerFast`).

### `system/`: reusable drivetrain, odometry and path-following library (from earlier seasons)
- `BasicHolonomicDrivetrain`: mecanum motor control (velocity/position/stop), counts-per-inch constants, `setPositionP`.
- `OdometryHolonomicDrivetrain`: adds odometry: heading correction, field-centric driving, go-to-position and waypoint path driving (`setPositionDrive(Pose2D[])`, straight lines between waypoints, re-aimed every loop from the Pinpoint).
- `OdometryModule` and friends, `FollowerOdometryModule` (Pedro follower pose as an `OdometryModule`).
- `PathServer`, `PathRoute`, `PedroPathBuilder`, `PathPlanRunner`: the Overlake Path Planner web app → Pedro paths + Ivy commands + route tags.

### `components/`: `OdometryModule` implementations
- `GoBildaPinpointOdometry` (uses the pod offsets from `pedro/Constants`), `AprilTagOdometry`, `IMUOdometry`.

### `pedro/`: Pedro Pathing configuration and tuning
- `Constants`: tuned Pedro config, including `X_POD_OFFSET_INCHES` / `Y_POD_OFFSET_INCHES`, which define the robot center (= turning center) for all odometry.
- `Tuning` and `procedures/`: AutoTune entry points and tuner procedures.

### `examples/`: basic drive examples (`TeleOpRobotCentric`, `TeleOpFieldCentric`), `PathPlanExample`, `PathPlanLegacy`, and `tuners/`. Not competition code.

### `zOldCode/`: archived code
`decode/` is last season's (DECODE) code: turret shooter, old helpers, autos, TeleOps. Everything in `zOldCode` is `@Disabled`. Reference only; don't build on it.

## Field conventions

- Inches everywhere, origin at the field center. Write converted inch values directly (e.g. `15.039`), never `/ 2.54` or centimeters in code or comments.
- +Y is the BLUE HIVE half, +X is 90° clockwise from +Y looking down. Heading 0 = +X, counter-clockwise positive. Checked on the robot: facing red, forward is −Y and right is −X.
- Everything is written once, for BLUE. Red = `FieldMap.forAlliance()` (x, y, h) → (−x, −y, h + 180).

### Orientation: where the drivers are and which way is which

Top-down view, drawn with blue on the left (same as the team's field map):

```
                               +X
                                ▲
              ┌──────────────────────────────────┐
              │ blue LEFT shot     red RIGHT shot  │
              │   (50, 13)            (50, -13)    │
   BLUE       │         ┃ ●          ● ┃          │        RED
   driver ──► │         ┃              ┃          │ ◄── driver
   faces −Y   │    bar  ┃      ·       ┃  bar     │    faces +Y
              │         ┃   (0, 0)     ┃          │
              │         ┃ ●          ● ┃          │
              │ blue RIGHT shot    red LEFT shot   │
              │   (-50, 13)           (-50, -13)   │
              └──────────────────────────────────┘
      +Y ◄──  (blue HIVE half)      (red HIVE half)  ──► −Y
                                ▼
                               −X
   ┃ = HIVE base bar (y = ±24.73, x from −19.5 to 19.5)    ● = CELL aim points (±13.5, ±13)
```

- The BLUE driver stands on the blue (+Y) side looking toward −Y. Their left is +X, their right is −X.
- The RED driver stands on the red (−Y) side looking toward +Y. Their left is −X, their right is +X.
- Field-centric "stick up" = away from the driver: blue → −Y, red → +Y.
- Robot heading: 90° faces +Y (toward blue), −90° faces −Y (toward red), 0° faces +X, 180° faces −X.
- Each shooter is on its own turret and aims on its own. Turret angle: 0 = shooting straight forward (toward the intake), CCW positive (+90 = out the robot's left side), reach ±170° (`Turret.minAngle`/`maxAngle`; TODO measure where the wires wrap). Turrets must point straight forward when zeroed (Auto init, ShotTuner init, TeleOp init without Auto first); after Auto, TeleOp keeps the hub's encoder counts. The ball leaves through the turret axis, so each turret aims from its axis: straight at the CELL + its ShotTable aim offset. The robot doesn't need to face anywhere to shoot, except that the CELL can't be in the 20° behind it.
- Pinpoint check: start the robot at (0, 0) facing red (−90°, the Shot Tuner start). Driving forward should make Y go down, strafing right should make X go down, turning left (CCW) should make H go up.
- LEFT / RIGHT CELL are as the driver sees them, standing on their own alliance's side looking at the HIVE. Blue LEFT is the +X CELL; red LEFT is the −X CELL.
- The active CELL is the one on the robot's half of the field (`AutoAimer.getActiveSide()`); you can't score into the other one from there.
- Shot points and the CELL aim point are written for one quadrant (blue, LEFT: +X, +Y) and mirrored/rotated to the others. Never duplicate them per quadrant.
- Robot center = turning center, defined by the Pedro-tuned Pinpoint pod offsets (= the wheelbase center in CAD). Turret axis offsets (CAD, set in `RobotHardware`) are measured from it: nectar 4.858 in forward, pollen 3.508 in back and 0.125 in left. Belt ratios (CAD): encoders on 24T pulleys, servos on 60T, pollen turret ring 162T, nectar 208T.
- Routing avoids the two HIVE base bars, the four FLOWERS (on the walls, 24 in from each wall's center: (72, 24), (−72, −24), (24, −72), (−24, 72), about 7 in wide × 5 in out) and the walls. The HIVES hang 30.6 in up, so the robot drives under them. Keep-out zone = obstacle grown by robot radius (half diagonal) + `OBSTACLE_MARGIN` (3 in), so the robot center staying outside means nothing can hit at any heading. Detour waypoints sit `WAYPOINT_CLEARANCE` (4 in, ≥ `routeTolerance`) outside the zones because the drivetrain cuts corners by up to `routeTolerance`. A target inside a keep-out zone is approached from the nearest point outside it: turn to the target heading there, then straight in.

## Robot behavior (competition TeleOp, gamepad 1)

| Input | Action |
|---|---|
| Sticks | Drive (field- or robot-centric by OpMode). Field-centric forward: blue → −Y (right → −X), red → +Y (`blueFieldCentricOffset = -90`, red + 180). |
| Y | HOLD the spot and heading the robot is on until any stick moves (turning only if the CELL is behind the robot, out of the turrets' reach). Doesn't route, so it also works next to a wall or the HIVE. |
| Start + Back (pressed together once; no need to keep holding) | Drive back to the TeleOp default start pose ((0, 0), blue 90°, red −90°) around the HIVE bars, then HOLD it until any stick moves. For stopping and re-initing from the same spot during testing. |
| D-pad up / down | Pollen target speed +/- `velocityStep` (50 ticks/s). Hold LT (> 0.3): nectar instead. Offsets add to the ShotTable speeds at every point and last for the TeleOp run. |
| Hold RT (> 0.3) | Shoot. The blocker opens and the intake feeds ONLY while `RobotHardware.shootersReady()`: both turrets within `Turret.onTargetTolerance` (2°) of pointing at the CELL, both flywheels within `Shooter.atSpeedTolerance` (100 ticks/s, over or under) of their targets, and both hoods (estimated from `hoodServoDegreesPerSecond`, since a servo can't report its position) within `hoodAngleTolerance` (0.5°) of their angles, all for where each turret is. Auto shoots by the same rule. A/B ignored while shooting. |
| B | Toggle intake + transfer |
| Hold A | Reverse intake + transfer |
| X | Toggle flower open (0.47) / closed (0). Starts open at init. |

- Turrets ALWAYS point at the active CELL (TeleOp and Auto). Flywheels ALWAYS spin, at the ShotTable velocities interpolated for each turret's position plus the D-pad offsets; hoods follow the ShotTable too (recomputed every loop). No off switch.
- No presets. Turning the robot is manual (Y only turns if the CELL is out of the turrets' reach).
- TeleOp default start (no Auto first): (0, 0), blue facing +Y (90°), red facing −Y (−90°). After Auto, TeleOp starts from `BaseAuto.lastPose` (static, lost on app restart/deploy).
- TeleOp position driving (Start + Back, Y hold) uses the team's `OdometryHolonomicDrivetrain`, NOT Pedro (tuned by `routeVelocity`, `routeTolerance`, `positionP`). Pedro is only used in Auto.

## How we write code here

- Don't add unnecessary code. No speculative features, no "just in case" branches, no extra abstractions. Remove things that become unused.
- No duplicated code, and it should be quick to find where something lives: hardware in `RobotHardware`, mechanisms in `parts/`, field data in `FieldMap`, shot data in `ShotTable`, logic in `helpers/`, OpModes are thin wrappers.
- Match the surrounding code: comment density, naming, idioms. Comments explain why, in plain words.
- Dashboard-tunable values: use plain `public static` primitive fields in an `@Config` class (last season's pattern). Read them every loop so edits apply live. Avoid nested config objects (see known issues).
- Hood values in shot data are ANGLES in degrees; `Shooter.setHoodAngle` converts to servo position. `ShotTuner` telemetry shows the angle to copy.
- Both shooters always fire together into the same CELL; they have separate velocities and hoods.
- Ask questions until the requirement is clear before writing a lot of code; give the plan first when asked for one.
- Don't commit or push unless asked.

## Lessons learned (principles)

- Prove telemetry is live before deciding a change "didn't work". A stopped OpMode leaves the last telemetry on screen; keep a counter like `Runtime (s)` visible.
- Prefer plain `public static` primitive fields for dashboard tuning. Nested config objects have been unreliable for us; don't rely on them for values you need to tune live.
- FTC Dashboard lists `@Config` classes by simple class name, so two classes with the same name (e.g. `code/parts/Shooter` and an old `Shooter`) collide and only one shows up. Edits then go to the wrong class. Keep `@Config` class names unique, or mark old ones `@Disabled` (the dashboard skips those).
- Know which values are live and which are only sent at init (motor PIDF/position P, start poses). Either re-send on change or say in a comment that a restart is needed.
- Telemetry should show the same condition the code acts on. A "ready" readout that uses a different rule than the actual shooting logic is misleading.
- Check the basics before tuning on top of them: confirm the flywheels actually reach their target speed before tuning shot values.
- Read each piece of hardware once per loop and reuse the value (or use bulk caching). Repeated reads cost loop time and can disagree within one loop.
- Every name `RobotHardware` asks for must exist in the robot config. Adding a device affects every OpMode, not just the one that uses it.
- Placeholders are marked `TODO` and treated as guesses until measured on the real field or robot.
- Before tuning a value, work out how sensitive the result is to it, and spend effort on the values that matter.
- Comments must match the values next to them. When a value changes, update its comment (e.g. where a number came from).
- Remove code that becomes unused instead of leaving it around.
- Settle conventions (axes, headings, LEFT/RIGHT) by testing on the robot, then write them down here.
- When behavior from the older `system/` library looks wrong, check its TODOs first.
- Big control or behavior changes on a branch will conflict with master; agree on them with the team before building.
