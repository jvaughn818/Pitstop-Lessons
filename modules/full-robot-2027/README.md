# Full Robot (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**Lesson 4.** Everything from the first three lessons on one robot: the
swerve drivetrain, the elevator and arm, and a new **intake** that picks up
game pieces. Autonomous routines drive paths, pick up pieces and score them,
and you can play the same game yourself in Teleop. It runs on **Java 25** and
WPILib 2027 (in beta).

## What you'll learn

- How a whole **command-based** robot is put together: four subsystems, each
  owning its own hardware, and one `RobotContainer` that combines them.
- How to build **game-piece actions** out of small subsystem commands with
  `Commands.parallel`, `andThen`, `Commands.sequence` and `withTimeout`.
- Why two commands can run at once only when they use **different
  subsystems**, so the robot can drive a path while it raises the elevator.
- How a **sensor** (a beam-break on a `DigitalInput`) and a **`Trigger`** turn
  "the robot let go of a piece" into a scored point.

## How to read this project

The same command-based shape as every lesson, with more subsystems. The
indented tree under `RobotContainer.java` shows how they are composed into
game-piece commands.

```text
Main.java                 starts WPILib, which creates Robot
 └─ Robot.java             the lifecycle: runs the CommandScheduler every 20 ms
     └─ RobotContainer.java   builds the robot and composes its commands
         ├─ subsystems/Drivetrain.java    swerve driving (sticks by default)
         │   └─ subsystems/SwerveModule.java   one wheel: drive + steer (x4)
         ├─ subsystems/Elevator.java      moveTo(height)
         ├─ subsystems/Arm.java           moveTo(angle), rides on the elevator
         ├─ subsystems/Intake.java        intake() / eject(), beam-break sensor
         │
         ├─ stow() / intakePosition() / scorePosition()
         │     = parallel(elevator.moveTo, arm.moveTo)
         ├─ intakePiece()   = parallel(intakePosition, intake.intake) → stow
         ├─ scorePiece()    = intake.eject → stow
         ├─ autos: scorePreload() → driveToPickup() → driveToGoalAndScore()
         │     each = parallel(FollowPath, a position) → intake/eject
         │
         ├─ commands/FollowPath.java   drives one path (needs only the drivetrain)
         ├─ GameField.java             the simulated game: pickup, goal, score
         └─ MechanismView.java         draws elevator + arm + intake (read last)
Constants.java            every number that describes the robot, in one place
```

1. **`RobotContainer.java`** first. It shows the whole robot: the four
   subsystems, which button starts which command, and how the autos are built
   out of the subsystems' small commands.
2. **`subsystems/Intake.java`**: the new subsystem. Rollers, a beam-break
   sensor, and how simulation pretends to be a game piece.
3. **`commands/FollowPath.java`**: a command written as its own class, which
   drives the robot along a path.
4. **`subsystems/Elevator.java`** and **`subsystems/Arm.java`**: the same as
   lesson 3. Skim them if you've done it.
5. **`subsystems/Drivetrain.java`** and **`subsystems/SwerveModule.java`**: the
   same as lessons 1 and 2.
6. **`GameField.java`**: the small game the simulation plays: where you pick
   up, where you score, and the score.
7. **`Constants.java`**: the field positions and limits you'll change in
   *Things to try*.
8. **`Robot.java`**, **`Main.java`** and **`MechanismView.java`**: the same in
   almost every project. You rarely edit them.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

1. Click **Start**. The first build takes a minute.
2. Open the Driver Station's **Auto** tab and pick **Two pieces**.
3. Choose **Auto** and click **Enable**.

The robot starts holding a piece. It drives to the goal while raising the
elevator and arm, scores, turns around to pick up another piece from the
loading station, and comes back to score that one too.

AdvantageScope opens on the **Field** tab. The two arrows are the **loading
station** (bottom left) and the **goal** (top right); they point the way the
robot faces to use them. The other tabs:

- **Mechanism**: the elevator and arm from the side. The intake on the end of
  the arm turns yellow while it holds a piece.
- **Swerve**: the four modules, as in lesson 1.
- **Intake & Score**: roller speed, a gold stripe while the robot holds a
  piece, and the score.

## Playing it in Teleop

Click the Driver Station first so it gets the keys.

| Action | Gamepad | Keyboard |
|--------|---------|----------|
| Drive | Left stick | W A S D |
| Spin | Right stick | ← → |
| Intake (hold) | Right trigger | O |
| Raise to score | Y | I |
| Let go of the piece | Left trigger | Q |
| Stow | A | K |
| Reset "forward" | View | R |

Drive to the loading station arrow and hold **O**: the arm goes down, the
rollers spin, and once the piece is in, the arm stows. Drive to the goal arrow,
press **I** to raise, then **Q** to score. A piece let go anywhere else, or
without raising first, counts as a miss.

## How it works

### Command-based in one paragraph

A **subsystem** is a piece of the robot with its own motors (`Drivetrain`,
`Elevator`, `Arm`, `Intake`). A **command** is an action that uses one or more
subsystems (`intake.intake()`). A **trigger** starts a command: a button
(`driver.y().onTrue(scorePosition())`) or any condition
(`new Trigger(intake::hasPiece)`). Every 20 ms, `Robot.robotPeriodic()` runs
the **CommandScheduler**, which calls each subsystem's `periodic()`, starts
commands whose triggers fired, and runs one step of each running command. A
subsystem runs one command at a time, so a new command that needs it
interrupts the old one. The drivetrain's **default command** (driving with the
sticks) runs whenever nothing else needs it.

### Putting the robot together

**Four subsystems** (`subsystems/`): `Drivetrain` and `SwerveModule` from
lessons 1 and 2, `Elevator` and `Arm` from lesson 3, and the new `Intake`.
Each one owns its hardware and offers small commands like `moveTo(...)`,
`intake()` and `eject()`.

**RobotContainer** builds bigger actions out of those commands:

- `Commands.parallel(a, b)` runs two commands at once and finishes when both
  are done. The autos drive a path *while* raising the elevator.
- `a.andThen(b)` runs one after the other: pick up a piece, *then* stow.
- `withTimeout(2.0)` gives up instead of waiting forever if the robot misses
  the piece.

A command can only use a subsystem that nothing else is using. The path
needs the drivetrain and `scorePosition()` needs the elevator and the arm, so
they can run at the same time.

**The intake's sensor** is a `DigitalInput` reading a beam-break: a beam of
light across the intake that a piece blocks. In simulation there is no real
piece, so `Intake.simulationPeriodic()` breaks the beam (with `DIOSim`) when
the rollers pull in a piece that is in reach, and clears it when they push it
out. The rest of the code can't tell the difference.

**Scoring** uses a `Trigger`: `new Trigger(intake::hasPiece).onFalse(...)`
runs a command the moment the robot lets go of a piece. `GameField` counts it
as scored if the robot is at the goal with the arm raised.

## Things to try

Each of these has a `TRY IT:` comment at the line to change.

- Change `Constants.Field.kScoringPose` (`Constants.java`) to move the goal.
  The autos follow it, because their paths are built from the same constant.
  If a path looks odd, move the `(4.3, 1.5)` waypoint the two return trips
  share (`driveToPickup()` in `RobotContainer.java`).
- Add a **Three pieces** auto in `RobotContainer.java` (`configureAutos()`):
  one more `driveToPickup()` and `driveToGoalAndScore()`.
- Make the driving slower while the elevator is up, so a tall robot doesn't
  tip (`configureDriving()` in `RobotContainer.java`; hint: scale the drive
  speeds by `elevator.getHeightMeters()`).
- Bind the right bumper (U key) to drive to the goal by itself
  (`configureButtons()` in `RobotContainer.java`): make a path from
  `drivetrain.getPose()` to the scoring pose and follow it. Wrap it in
  `Commands.defer(...)` so the path is made when you press the button, not
  when the robot boots.

## What's different from the 2026 version

Every change is marked in the code with a **`Changed in 2027:`** comment.
Search for it to see them all side by side with what 2026 used. The robot is
the same; the 2027 changes from lessons 1 to 3 all apply.

| 2026 | 2027 |
|------|------|
| Field origin in the blue corner, +x away from the blue wall | Origin at the field's center, +x toward the blue wall. The robot starts at (6.3, 0) facing 180°, and `Drivetrain.driverForward()` (180° on blue, 0° on red) keeps field-relative "forward" away from your wall |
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
| `Rotation2d.kZero`, `kCCW_90deg`, `kCW_90deg` | `Rotation2d.ZERO`, `CCW_90DEG`, `CW_90DEG` (`k180deg` is unchanged) |
| `Trajectory`, `TrajectoryGenerator.generateTrajectory` | `DrivetrainSplineTrajectory`, `DrivetrainSplineTrajectoryGenerator.generate` |
| `Trajectory.State`: `sample()`, `poseMeters`, `velocityMetersPerSecond` | `DrivetrainSplineSample`: `sampleAt()`, `pose`, `forwardVelocity()` |
| `getStates()`, `getTotalTimeSeconds()` | `getSamples()`, `duration()` |
| `ChassisSpeeds` (`vxMetersPerSecond`, ...), `fromFieldRelativeSpeeds` | `ChassisVelocities` (`vx`, `vy`, `omega`), `toRobotRelative` |
| `SwerveModuleState` (`speedMetersPerSecond`) | `SwerveModuleVelocity` (`velocity`) |
| `toSwerveModuleStates`, `toChassisSpeeds`, `desaturateWheelSpeeds` | `toSwerveModuleVelocities`, `toChassisVelocities`, `desaturateWheelVelocities` (returns the array) |
| `state.optimize(...)`, `cosineScale(...)` change the state in place | they return a new value, so they chain |
| `getState()`, `getDesiredState()`, `setDesiredState()`, `getVelocityMetersPerSecond()` | `getVelocity()`, `getDesiredVelocity()`, `setDesiredVelocity()`, `getWheelVelocity()` |
| `drive(xMetersPerSecond, yMetersPerSecond, omegaRadiansPerSecond, ...)` | `drive(vx, vy, omega, ...)` |
| Drivetrain telemetry `MeasuredStates`, `DesiredStates`, `ChassisSpeeds` | `MeasuredVelocities`, `DesiredVelocities`, `ChassisVelocities` (plus `MeasuredStates` / `DesiredStates` arrays for AdvantageScope's Swerve tab) |
| `odometry.getPoseMeters()` | `odometry.getPose()` |
| `LinearSystemId.createDCMotorSystem` | `Models.angularPositionFromPhysicalConstants` |
| `sim.getPositionMeters()`, `getAngleRads()`, `getAngularPositionRad()`, `getAngularVelocityRadPerSec()` | `getPosition()`, `getAngle()`, `getAngularPosition()`, `getAngularVelocity()` |
| `DCMotor.KtNMPerAmp`, `rOhms`, `KvRadPerSecPerVolt` | `DCMotor.Kt`, `R`, `Kv` |
| `TimedRobot.kDefaultPeriod` | `TimedRobot.DEFAULT_PERIOD` |
| Test mode, `testInit()` | Utility mode, `utilityStart()` |

The ideas (subsystems, commands, composing them into game-piece actions) are
exactly the same.
