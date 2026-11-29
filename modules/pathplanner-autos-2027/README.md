# PathPlanner Autos (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**Lesson 5.** The full robot from lesson 4, but its autos aren't written in
Java any more. You draw them in the **PathPlanner** tab, the same tool most
FRC teams use. The code tells PathPlanner how to drive the robot and gives it
a few commands it can call by name. Everything else (where the robot goes,
how fast, and when the elevator goes up) is in PathPlanner's files.

It runs on **Java 25** and WPILib 2027, with PathPlannerLib's 2027 build for
SystemCore (`2027.0.0-alpha-4.1`). Both are still in alpha, so their APIs may
change before the season release. The PathPlanner tab saves the same file
format (`2025.0`) that PathPlannerLib 2027 reads.

## What you'll learn

- How **PathPlanner** splits an auto into **paths** (single drives) and
  **autos** (paths and commands in order), and where those live as files under
  `src/main/deploy/pathplanner/`.
- How **`AutoBuilder`** connects PathPlanner to your drivetrain, and how its
  follower (`PPHolonomicDriveController`) uses feedforward plus P, like
  `FollowPath` in lesson 2.
- How **named commands** and **event markers** let a drawn auto run your Java
  commands, between paths and while driving.
- Why a change in PathPlanner needs a **Restart** but no code change.

## How to read this project

Every command-based robot has the same shape. Read the files in this order;
each one has comments explaining how it works.

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        the lifecycle: runs the CommandScheduler every 20 ms
     └─ RobotContainer.java   builds the robot: subsystems, buttons, named commands, autos
         ├─ subsystems/Drivetrain.java    swerve drive, plus configurePathPlanner() (AutoBuilder)
         │   └─ subsystems/SwerveModule.java   one wheel: drive and steer motors
         ├─ subsystems/Elevator.java      lifts the arm to a height (profile + feedforward + PID)
         ├─ subsystems/Arm.java           the same pattern, with gravity that depends on angle
         ├─ subsystems/Intake.java        rollers and a beam-break sensor
         ├─ GameField.java                the simulated game: pickup, goal, score
         └─ MechanismView.java            draws the robot for AdvantageScope (read last)
Constants.java       every number that describes the robot, in one place

src/main/deploy/pathplanner/    PathPlanner's files (not Java)
 ├─ settings.json     the robot's size, mass and motors (PathPlanner's Settings)
 ├─ paths/*.path      one file per path: waypoints, event markers, constraints
 └─ autos/*.auto      one file per auto: paths and named commands in order
```

1. **`RobotContainer.java`** first. `registerNamedCommands()` gives
   PathPlanner its commands, and `configureAutos()` turns every `.auto` file
   into an entry in the Auto tab.
2. **`subsystems/Drivetrain.java`**, `configurePathPlanner()`: how
   `AutoBuilder` learns to read and drive this robot. The rest of the file is
   the swerve drive from earlier lessons.
3. **The PathPlanner tab** (or the files in `src/main/deploy/pathplanner/`):
   the paths and autos themselves.
4. **`Constants.java`**: the `Path` section holds the follower's gains.
5. **`subsystems/Elevator.java`**, **`Arm.java`** and **`Intake.java`**: the
   mechanisms the named commands use, as in lesson 4.
6. **`GameField.java`**, **`MechanismView.java`**, **`Robot.java`** and
   **`Main.java`**: support code. You rarely edit them.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

1. Click **Start**. The first build takes a minute.
2. Open the Driver Station's **Auto** tab and pick **Two Pieces**.
3. Choose **Auto** and click **Enable**.

The robot scores its preloaded piece, picks up another at the loading
station, and scores that one too, all in about 10 seconds. AdvantageScope's
**Field** tab shows the path being followed (orange line) and a green ghost
where PathPlanner wants the robot to be right now.

Teleop drives and scores exactly like lesson 4 (View, the R key, resets
"forward").

## Looking at the autos

Switch the right-hand pane from **AdvantageScope** to **PathPlanner**.

- **Paths** are single drives: *Start to Goal*, *Goal to Pickup* and
  *Pickup to Goal*. Click one to see its curve. The small dots are control
  points: drag them to bend the path.
- **Autos** string paths and commands together. *Two Pieces* is: drive Start
  to Goal, **Score**, drive Goal to Pickup, **Intake**, drive Pickup to Goal,
  **Score**, **Stow**. *Score Preload* is just the first drive, **Score** and
  **Stow**.

Change something in PathPlanner, then click **Restart** on the Driver
Station. The robot reads PathPlanner's files when it starts, so you don't
need to change any code.

## How it works

### Command-based in one paragraph

A **subsystem** is a piece of the robot with its own motors (`Drivetrain`,
`Elevator`, `Arm`, `Intake`). A **command** is an action that uses one or more
subsystems (`intake.eject()`). A **trigger** starts a command, usually a
button. Every 20 ms, `Robot.robotPeriodic()` runs the **CommandScheduler**,
which calls each subsystem's `periodic()`, starts commands whose triggers
fired, and runs one step of each running command. A subsystem runs one command
at a time. A PathPlanner auto is just one more command: `AutoBuilder` builds
it from the `.auto` file as a sequence of path-following commands and your
named commands, and the scheduler runs it like any other.

### PathPlanner's files

They are in `src/main/deploy/pathplanner/`. On a real robot, deploying copies
everything under `src/main/deploy/` onto the robot; in simulation the files are
read straight from the project. Either way, `AutoBuilder` reads them once, at
startup.

| File | What it holds |
|------|---------------|
| `settings.json` | The robot's size, mass, wheels and motors, from PathPlanner's **Settings**. Read by `RobotConfig.fromGUISettings()`. |
| `paths/Start to Goal.path` | One path: its waypoints, event markers, constraint zones and speed limits. |
| `paths/Goal to Pickup.path`, `paths/Pickup to Goal.path` | The other two paths. |
| `autos/Two Pieces.auto` | One auto: a list of steps, each a path (by name) or a named command (by name). |
| `autos/Score Preload.auto` | A shorter auto: one path, **Score**, **Stow**. |

They're plain JSON, so you can read them in the editor too. The name of an
auto in the Auto tab is its file name without `.auto`.

### Telling PathPlanner how to drive

`Drivetrain.configurePathPlanner` calls `AutoBuilder.configure(...)` with five
things from the drivetrain: where the robot is, how to reset that, how fast
it's going, how to drive it, and how hard to correct when it's off the path
(`Constants.Path`). After that, `AutoBuilder` can turn any path or auto into a
command.

### The follower

`PPHolonomicDriveController` is PathPlanner's version of `FollowPath` from
lesson 2. Every loop it looks up where the path says the robot should be,
then drives the path's own speed (**feedforward**) plus a **P** correction
toward the path (`kTranslationP`) and a separate P for the heading
(`kHeadingP`). PathPlanner plans that speed from `settings.json`, so it knows
how fast this robot can really accelerate.

### Named commands

`RobotContainer.registerNamedCommands`: PathPlanner can't see your Java code,
so you give it commands by name:

| Name | What it does |
|------|--------------|
| `ScorePosition` | Raise the elevator and arm to score |
| `IntakePosition` | Lower the arm to pick up |
| `Stow` | Elevator down, arm tucked in |
| `Intake` | Run the rollers until there's a piece (gives up after 2 s) |
| `Score` | Push the piece out |

The names in PathPlanner must match these exactly. A name nobody registered
is skipped without any warning. They must be registered *before*
`buildAutoChooser()` loads the autos, which is why the constructor calls
`registerNamedCommands()` first.

### Event markers

Event markers run a named command *while* the robot drives. Open *Start to
Goal* and look at the **Raise** marker at the very start: the elevator goes up
on the way to the goal instead of after it arrives. In lesson 4 that took a
`Commands.parallel(...)` in Java.

### Linked waypoints

Linked waypoints share a position between paths. The **Goal** end of *Start to
Goal* is linked to the start of *Goal to Pickup* and the end of *Pickup to
Goal*. Drag it in one path and the others follow, so the paths always meet.
They don't read `Constants.Field`, so if you move the goal there, move the
waypoint too.

### The Auto tab

It is filled in by `AutoBuilder.buildAutoChooser()`, which lists every auto in
PathPlanner. A new auto shows up after **Restart**.

## Things to try

Each of these has a `TRY IT:` comment in the code. Most are changes in the
PathPlanner tab; the comment marks the code they affect.

- Make a **Three Pieces** auto (see `RobotContainer.configureAutos`). In
  PathPlanner, duplicate *Two Pieces* and add *Goal to Pickup*, **Intake**,
  *Pickup to Goal* and **Score** again before the final **Stow**. It scores
  all three, but takes about 17 seconds, and a match's auto is only 15. Make it
  fit: the paths use PathPlanner's default constraints (**Settings**), so raise
  the max velocity to 4.0 m/s and the max acceleration to 3.0 m/s². That gets
  it to about 14 seconds.
- Move the **Raise** marker in *Pickup to Goal* to the very end (it runs
  `ScorePosition`, in `RobotContainer.registerNamedCommands`). The robot now
  waits at the goal for the elevator. Watch how much slower the auto gets.
- Add a **constraint zone** that slows the robot to 1 m/s near the loading
  station, so it lines up more carefully. (Raise `Intake`'s 2-second timeout
  in `RobotContainer.registerNamedCommands` if it starts missing.)
- Set `kTranslationP` in `Constants.Path` (`Constants.java`) to `0.0`. With no
  correction, the robot drifts from the ghost, just like lesson 2.
- In PathPlanner's **Settings**, lower **True Max Drive Speed** from 4.5 to
  4.0 and restart. Every auto gets much slower. PathPlanner works out how hard
  the robot can accelerate from this number (read in
  `Drivetrain.configurePathPlanner`), so a value too far below the motors'
  real top speed tells it the robot is weak.
- Real teams mirror their autos for the red alliance. Find the `() -> false`
  in `Drivetrain.configurePathPlanner` and read what it would do.

## What's different from the 2026 version

Every change is marked in the code with a **`Changed in 2027:`** comment.
Search for it to see them all side by side with what 2026 used. The paths,
autos and named commands are the same files as in 2026; only the Java changed.

| 2026 | 2027 |
|------|------|
| `PathplannerLib.json` vendordep | `PathplannerLibSystemCoreAlpha.json` (PathPlannerLib `2027.0.0-alpha-4.1`) |
| `AutoBuilder.configure(...)` with `ChassisSpeeds` | the same call with `ChassisVelocities` |
| `AutoBuilder.buildAutoChooser()` returns a `SendableChooser` | returns a `Selectable` |
| `driveRobotRelative(ChassisSpeeds)`, `getRobotRelativeSpeeds()` | `driveRobotRelative(ChassisVelocities)`, `getRobotRelativeVelocities()` |
| `DriverStation.reportError(...)` | `DriverStationErrors.reportError(...)` |
| Path and target `StructPublisher`s for PathPlanner's logging | `Telemetry.log("Drivetrain/Path", ...)` and `"Drivetrain/PathTarget"` |
| `frc.robot` package | `first.robot` (and `first.Main`) |
| `edu.wpi.first.wpilibj...` / `edu.wpi.first.math...` imports | `org.wpilib...` (`org.wpilib.framework`, `org.wpilib.math`, `org.wpilib.system`, ...) |
| `edu.wpi.first.wpilibj2.command` | `org.wpilib.command2` |
| `edu.wpi.first.math.system.plant.DCMotor` | `org.wpilib.math.system.DCMotor` |
| `DigitalInput` in `edu.wpi.first.wpilibj` | `org.wpilib.hardware.discrete.DigitalInput` (`DIOSim` works the same way) |
| `DriverStation.isDisabled()` | `RobotState.isDisabled()` |
| NetworkTables publisher fields (`DoublePublisher`, `StructPublisher`, ...) | `Telemetry.log("Intake/HasPiece", value)`, under `/Telemetry/` |
| `SmartDashboard.putData(mechanism)` | `Telemetry.log("Mechanism", mechanism)` every loop |
| `SendableChooser` + `SmartDashboard.putData` | `Selectable` + `Tunables.publish`; `addDefault` / `add` |
| Xbox `back()` (and `start()`) | `view()` (and `menu()`) |
| `MathUtil.clamp` | Java's `Math.clamp` |
| `Rotation2d.kZero`, `kCCW_90deg` | `Rotation2d.ZERO`, `CCW_90DEG` (`k180deg` is unchanged) |
| `ChassisSpeeds` (`vxMetersPerSecond`, ...), `fromFieldRelativeSpeeds` | `ChassisVelocities` (`vx`, `vy`, `omega`), `toRobotRelative` |
| `SwerveModuleState` (`speedMetersPerSecond`) | `SwerveModuleVelocity` (`velocity`) |
| `toSwerveModuleStates`, `toChassisSpeeds`, `desaturateWheelSpeeds` | `toSwerveModuleVelocities`, `toChassisVelocities`, `desaturateWheelVelocities` (returns the array) |
| `state.optimize(...)`, `cosineScale(...)` change the state in place | they return a new value, so they chain |
| `getState()`, `getDesiredState()`, `setDesiredState()`, `getVelocityMetersPerSecond()` | `getVelocity()`, `getDesiredVelocity()`, `setDesiredVelocity()`, `getWheelVelocity()` |
| `drive(xMetersPerSecond, yMetersPerSecond, omegaRadiansPerSecond, ...)` | `drive(vx, vy, omega, ...)` |
| Drivetrain telemetry `MeasuredStates`, `DesiredStates`, `ChassisSpeeds` | `MeasuredVelocities`, `DesiredVelocities`, `ChassisVelocities` (plus `MeasuredStates` / `DesiredStates` arrays for AdvantageScope's Swerve tab) |
| `odometry.getPoseMeters()` | `odometry.getPose()` |
| `LinearSystemId.createDCMotorSystem` | `Models.singleJointedArmFromPhysicalConstants` |
| `sim.getPositionMeters()`, `getAngleRads()`, `getAngularPositionRad()`, `getAngularVelocityRadPerSec()` | `getPosition()`, `getAngle()`, `getAngularPosition()`, `getAngularVelocity()` |
| `DCMotor.KtNMPerAmp`, `rOhms`, `KvRadPerSecPerVolt` | `DCMotor.Kt`, `R`, `Kv` |
| `TimedRobot.kDefaultPeriod` | `TimedRobot.DEFAULT_PERIOD` |
| Test mode, `testInit()` | Utility mode, `utilityInit()` |

The ideas (PathPlanner's paths and autos, AutoBuilder, named commands, event
markers) are exactly the same.
