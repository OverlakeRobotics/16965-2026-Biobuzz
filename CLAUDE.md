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
- `RobotHardware`: the ONLY place that touches `hardwareMap`. Builds the two shooters (`pollen` = flywheelP, `nectar` = flywheelN; no hoods for now); BOTH ARE FIXED, shooting out the robot's LEFT, exits at `POLLEN_FORWARD_OFFSET` / `NECTAR_FORWARD_OFFSET`; `new RobotHardware(hardwareMap, true)` (the turret TeleOps only) puts pollen on `pollenTurret` instead = CR servos `turretP1` + `turretP2`, REV Through Bore encoder on the `intake` motor's encoder connector, zeroed at init shooting out the robot's FRONT (toward the intake); `pollenTurret` is null otherwise), the `blocker` (ONE servo `blocker` for both shooters, chained), the `intake` (intake + transfer motors), the `flower` (ONE servo `flower`), and (via `createDrivetrain()`) the TeleOp odometry drivetrain (on the Pinpoint directly for `ShotTuner`; competition TeleOp passes in the Pedro follower's pose instead). `shootersReady()` is both flywheels at speed; THE shooting rule is `AutoAimer.readyToShoot()`, which adds the robot's heading.
- `FieldMap`: field and robot dimensions, the obstacles (two HIVE base bars, four FLOWERS, the walls), the CELL aim point (`cellAimX/Y`, dashboard-tunable), `TargetSide` LEFT/RIGHT, `forAlliance()` (blue → red, 180° rotation), and `routeTo()` (Dijkstra route around the obstacles for the guide button).
- `ShotTable`: one table per shooter, `POLLEN` and `NECTAR`. Each spot is where that shooter's exit was (x, y) and the flywheel velocity. No aim offset (the robot turns to aim both at the CELL aim point; tune `FieldMap.cellAimX/Y` if shots are off to one side) and no hood. `velocityAt(table, shooterPosition, isRed)` interpolates by position (inverse-distance-squared; exact on a spot), so each shooter is set for wherever it is. Distance to the CELL alone wasn't enough: spots the same distance away needed different settings. ALL values are estimates (see the TODO above `POLLEN`: the old fixed-shooter tuned spots moved to pollen's exit, plus a velocity fit against distance, all tuned with a hood); tune with ShotTuner. Copy a row from each shooter's ShotTuner "entry" line (already converted to the table quadrant from either side). Written for ONE quadrant (blue, LEFT, +X +Y) and mirrored to the other three by `toTableQuadrant`.
- `parts/`: mechanisms. `Shooter` (one flywheel: runs on the motor's default velocity PIDF for now; the shared `velocityP/I/D/F` and the line that sends them at init are commented out until they are tuned; at-speed check, motor current for `BallCounter`), `Turret` (the pollen turret, turret TeleOps only: two CR servos on the same power + belt + Through Bore encoder; angle from encoder ticks and belt ratio; `turnTo` = one PD + static-friction step, must run every loop, which `AutoAimer.aimShooters` does; travel = `CENTER_ANGLE` (−90, shooting out the front) ∓ `travel` (180°, TODO measure), so its ends shoot out the back; gains `turnP/D/S` live on the dashboard; on-target check), `Blocker` (one servo, closed (balls blocked) at its zero / open 60° from it, remembers which it was last told), `Intake` (intake + transfer, always together, run without encoder, reports its direction), `Flower` (one servo, open/closed).
- `helpers/`: shared logic. `AutoAimer` (active CELL, each shooter's exit position on the field, `getAimHeading()` = the robot heading that points the robot's left straight at the CELL from the point halfway between the two exits, `minusXSideAimShift` (3 in, dashboard-tunable) moves the aim point toward −Y while the robot is on the −X half of the field, because shots from there landed too far toward +Y on the robot; the +X half is untouched; an estimate, cause not found, `isHeadingOnTarget()` within `headingTolerance` (3°), `headingCorrection` / `pollenTurretCorrection` (the TeleOp D-pad aim changes, `AimCorrection`, added to the aim heading / the turret angle), `aimShooters()` sets both flywheels (and steers the pollen turret), `readyToShoot()` = THE shooting rule, `getPollenVelocity()` / `getNectarVelocity()` / `getTablePosition()` for ShotTuner), `AimCorrection` (hand aim changes per field spot, interpolated), `BaseTeleOp` (all competition TeleOp logic; subclasses only pick the alliance and whether pollen is on its turret), `BaseAuto` (follows a Path Planner route with Pedro Pathing and runs route tags; sets the flywheels every loop and turns to the aim heading at `shoot` nodes; stores `lastPose` for TeleOp). `BallCounter` (how many POLLEN and NECTAR the robot holds: in and out through the intake from the Limelight's running totals, out through a shooter from a change in that flywheel's current while the blocker is open or just closed; `shotCurrentChange` and `shotWindowSeconds` are sample values, not calibrated; static counts carry from Auto into TeleOp; `update()` runs every loop after the blocker and intake are set).
- THE LIMELIGHT IS COMMENTED OUT FOR NOW, behind `// LIMELIGHT:` markers in `RobotHardware`, `BaseTeleOp`, `BaseAuto` and `RobotTester`; the whole `BallCounter` class is inside a `/* LIMELIGHT:` block. The robot config doesn't need `limelight`. To bring it back, search for the marker, uncomment, and add `limelight` to the config. Ball camera: a Limelight 3A looking down on the intake (config name `limelight`). Counting runs ON the camera, in the Python script in pipeline 0. The script, its tuning notes, test tools and recorded frames are in `scratch/` (not in git): `scratch/ball_counter_snapscript.py` is the copy on the camera. It sends `llpython` [0] frame number, [1]/[2] pollen in/out, [3]/[4] red in/out, [5]/[6] blue in/out, and reads `llrobot` [0] intake direction (+1 in, −1 reversing, 0 stopped). `Limelight3A.updatePythonInputs` is a blocking web request, so `BallCounter` sends the direction only when it changes. With the camera plugged into a computer by USB it is at `172.29.0.1`: API on port 5807 (`/upload-python?index=0` with the script as the body), stream on 5800, web UI on 5801.
- `opmodes/`: `ShotTuner` (red; drives exactly like the old `ManualTestTeleOp` it replaced: plain robot-centric velocity drive, NOT a `BaseTeleOp` subclass, so no `positionP` and no Y/guide. The shooters are aimed by turning the robot until "Heading error" is near 0; D-pad up/down sets velocity by hand, A switches pollen/nectar, B toggles intake, hold X reverses it, blocker always open; telemetry is position/heading, CELL, D-pad mode, per shooter the ShotTable entry to copy and its measured velocity, controls), `RobotTester` (everything by hand, nothing automatic: D-pad up/down both flywheels' speed ±`flywheelStep`, hold RT opens the blocker and feeds without waiting for ready, B/A/X intake and flower as in TeleOp; driving is commented out behind `// DRIVE:` until the Pinpoint and drive motors are in the config), `MotorTester`, `PathPlanner` (runs whatever route is uploaded live through `PathServer`).
- `opmodes/TeleOps/`: `RedTeleOp` / `BlueTeleOp` (both shooters fixed), each a tiny subclass of `BaseTeleOp`, and `RedTurretTeleOp` / `BlueTurretTeleOp` ("Pollen Turret": the same with pollen on its turret; the turret must be shooting out the robot's front at init, and the config needs `turretP1` / `turretP2`). All robot-centric; there are no field-centric TeleOps.
- `opmodes/Autos/`: `Red`/`Blue` × `Main` (shoot RIGHT from its corner spot, GARDEN pickup, shoot RIGHT again from the same spot, park; the same plan as `OneCell` from the corner spot) / `BothCells` (shoot RIGHT, GARDEN pickup, shoot LEFT, park) / `OneCell` (shoot RIGHT twice, park) / `DelayedShot` (start on the +X wall at (63, 40), clear of the FLOWER, wait 17 s, shoot LEFT, park) Autos, each a tiny subclass of `BaseAuto` pointing at its `pathJsons/biobuzz/` route. Route tags handled by `BaseAuto`: `intake`, `flower`, `shoot`, `startShoot`/`endShoot`; there is no `autoAim` (a `shoot` node turns the robot), so the `autoAim` tags still in the `Main` and `OneCellCornerFast` routes are ignored. Those routes and the corner shot spots were laid out for two fixed shooters.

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
- Robot heading: 90° faces +Y (toward blue), −90° faces −Y (toward red), 0° faces +X, 180° faces −X.
- BOTH SHOOTERS ARE FIXED, shooting straight out the robot's LEFT, side by side (exits 8.4 in apart front to back; offsets from the robot center are in `RobotHardware`, from CAD). The robot turns to aim them (Y in TeleOp, `shoot` nodes in Auto), and shooting waits for the heading. The aim point is halfway between the two exits, so each lands 4.2 in to its own side of the CELL aim point. In the Pollen Turret TeleOps only, pollen is on a turret that aims itself straight at the CELL from its own axis, the robot turns to aim nectar alone (aim point = the nectar exit), and shooting waits for the turret (`Turret.onTargetTolerance`, 2°) and both flywheels but NOT for the heading: it shoots even when nectar isn't lined up (that nectar misses). Turret angles are the way it SHOOTS: 0 = out the robot's left, CCW positive (+90 = out the back, 180 = out the right, −90 = toward the intake). It turns ±180° from shooting out the FRONT (toward the intake) and must be there at init. Auto, ShotTuner and the testers don't use the turret (nothing holds it there). The two-turret planner and CAD clearance grid were removed (last in git at 1d856f7).
- Pinpoint check: start the robot at (0, 0) facing red (−90°, the Shot Tuner start). Driving forward should make Y go down, strafing right should make X go down, turning left (CCW) should make H go up.
- LEFT / RIGHT CELL are as the driver sees them, standing on their own alliance's side looking at the HIVE. Blue LEFT is the +X CELL; red LEFT is the −X CELL.
- The active CELL is the one on the robot's half of the field (`AutoAimer.getActiveSide()`); you can't score into the other one from there.
- Shot points and the CELL aim point are written for one quadrant (blue, LEFT: +X, +Y) and mirrored/rotated to the others. Never duplicate them per quadrant.
- Robot center = turning center, defined by the Pedro-tuned Pinpoint pod offsets (= the wheelbase center in CAD). Shooter exit offsets (CAD, set in `RobotHardware`) are measured from it: nectar 4.858 in forward, pollen 3.508 in back.
- Routing avoids the two HIVE base bars, the four FLOWERS (on the walls, 24 in from each wall's center: (72, 24), (−72, −24), (24, −72), (−24, 72), about 7 in wide × 5 in out) and the walls. The HIVES hang 30.6 in up, so the robot drives under them. Keep-out zone = obstacle grown by robot radius (half diagonal) + `OBSTACLE_MARGIN` (3 in), so the robot center staying outside means nothing can hit at any heading. Detour waypoints sit `WAYPOINT_CLEARANCE` (4 in) outside the zones because the Pedro follower rounds the corner at a waypoint (TODO: check on the robot how far it cuts in). A target inside a keep-out zone (the corner shot spots) is approached from the nearest point outside it: turn to the target heading there, then straight in.

## Robot behavior (competition TeleOp, gamepad 1)

| Input | Action |
|---|---|
| Sticks | Drive (robot-centric). |
| Y | TURN so the robot's left (where both shooters shoot) points at the active CELL, then HOLD that spot and heading until any stick moves. Only turns, doesn't route, so it also works next to a wall or the HIVE. |
| Guide (center "mode"/logo button) | Drive back to the TeleOp default start pose ((0, 0), blue 90°, red −90°) around the HIVE bars, then HOLD it until any stick moves. For stopping and re-initing from the same spot during testing. |
| D-pad up / down | Change the robot's aim heading (nectar's aim, and pollen's when it's fixed) by `aimStep` (1°) counter-clockwise / clockwise seen from above, at the spot the robot is on. If Y is holding, the robot turns to the new heading right away. |
| D-pad left / right | Pollen Turret TeleOps only: change the pollen turret's aim by `aimStep` counter-clockwise / clockwise at this spot. |
| Hold RT (> 0.3) | Shoot. The blocker opens and the intake feeds ONLY while `AutoAimer.readyToShoot()`: the robot's heading within `AutoAimer.headingTolerance` (3°) of the aim heading (not needed in the Pollen Turret TeleOps, which wait for the turret instead) and both flywheels within `Shooter.atSpeedTolerance` (100 ticks/s, over or under) of their targets. Auto shoots by the same rule. A/B ignored while shooting. |
| B | Toggle intake + transfer |
| Hold A | Reverse intake + transfer |
| X | Toggle flower up (open, 145° from its zero) / down (closed, collecting, 10°). Starts up at init. |

- D-pad aim changes (`helpers/AimCorrection`, one map for the robot heading, one for the pollen turret) are kept at the field spot where they were made (by robot center, field coordinates, not mirrored) and interpolated everywhere else inverse-distance-squared like `ShotTable`, exact on a spot. One change = the same change everywhere (a slipped turret belt). A press within `AimCorrection.spotRadius` (12 in) of an earlier spot replaces it. Kept for the TeleOp run; Auto has none. There is no manual flywheel speed adjustment in competition TeleOp (removed for these); tune `ShotTable` with ShotTuner.
- Flywheels ALWAYS spin, at the ShotTable velocities interpolated for each shooter's position (recomputed every loop). No off switch.
- No presets. Y turns the robot to shoot; the driver can also turn it by hand (telemetry shows "Heading error").
- TeleOp default start (no Auto first): (0, 0), blue facing +Y (90°), red facing −Y (−90°). After Auto, TeleOp starts from `BaseAuto.lastPose` (static, lost on app restart/deploy).
- In TeleOp the sticks drive through the team's `OdometryHolonomicDrivetrain` (velocity drive; `positionP` holds it still with the sticks released). The buttons (guide, Y) drive through the Pedro follower: straight Pedro paths between the waypoints `FieldMap.routeTo()` picks, then a Pedro hold. The follower owns the Pinpoint and the drivetrain reads its pose (`FollowerOdometryModule`). The two never write the motors in the same loop: a button calls `releaseMotors()` (zero power, plain power mode, which Pedro was tuned with) and a stick stops the follower and takes them back.

## How we write code here

- Don't add unnecessary code. No speculative features, no "just in case" branches, no extra abstractions. Remove things that become unused.
- No duplicated code, and it should be quick to find where something lives: hardware in `RobotHardware`, mechanisms in `parts/`, field data in `FieldMap`, shot data in `ShotTable`, logic in `helpers/`, OpModes are thin wrappers.
- Match the surrounding code: comment density, naming, idioms. Comments explain why, in plain words.
- Dashboard-tunable values: use plain `public static` primitive fields in an `@Config` class (last season's pattern). Read them every loop so edits apply live. Avoid nested config objects (see known issues).
- There are no hoods for now: shot data is flywheel velocity only.
- Both shooters fire together into the same CELL, through one shared blocker; they have separate velocities. 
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
