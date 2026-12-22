# Swerve Drive (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

A simulated **swerve drivetrain** you can drive around the field from the
Pitstop Driver Station. It uses only WPILib 2027: four simulated modules,
kinematics, odometry, and three autonomous routines. It runs on **Java 25**.

> WPILib 2027 is in beta (this project uses `2027.1-1.0-beta`, Beta 1). APIs may
> still change before the season release.

## What you'll learn

- How **swerve kinematics** turns one robot motion ("forward, left, and spin")
  into a speed and an angle for each of the four wheels, and back again.
- What a **module state** is (in 2027, a `SwerveModuleVelocity`), and how each
  module reaches it with a drive and a steer control loop.
- The difference between **field-relative** and **robot-relative** driving.
- How **odometry** tracks where the robot is on the field from its wheels and
  gyro, and how to watch it in **AdvantageScope**.

## How to read this project

Every command-based robot has the same shape. Read the files in this order;
each one has comments explaining how it works.

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        the lifecycle: runs the CommandScheduler every 20 ms
     └─ RobotContainer.java   builds the robot: the drivetrain, the sticks and buttons, autos
         └─ subsystems/Drivetrain.java     the subsystem: kinematics, odometry, telemetry
             └─ subsystems/SwerveModule.java   one wheel: drive and steer control loops
Constants.java       every number that describes the robot, in one place
```

1. **`RobotContainer.java`** first. It shows how the sticks become speeds,
   what A and B do, and how the autos are built from `driveFor(...)`.
2. **`subsystems/Drivetrain.java`**: the heart of the lesson. `drive()` does
   field-relative driving and kinematics; `periodic()` runs odometry.
3. **`subsystems/SwerveModule.java`**: how one module turns a speed and an
   angle into motor volts.
4. **`Constants.java`**: the robot's size, gearing and top speeds.
5. **`Robot.java`** and **`Main.java`**: the same in almost every project. You
   rarely edit them.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Driving it

1. Click **Start**. The first build takes a minute.
2. In the Driver Station, choose **Teleop** and click **Enable**.
3. Drive with a gamepad, or the keyboard:

| Control | Gamepad | Keyboard |
|---------|---------|----------|
| Drive (forward, back, sideways) | Left stick | W A S D |
| Spin | Right stick left/right | ← → |
| Make the current direction "forward" | A | K |
| Switch field-relative / robot-relative | B | L |

**Field-relative** (the default) means pushing forward always drives away from
your driver station wall, whichever way the robot faces. Switch to
robot-relative with B and feel the difference.

In 2027 the field's +x points toward the **blue** wall, so for a blue driver
"away from your wall" is the field's −x. `Drivetrain.driverForward()` gives
that direction for your alliance (the Driver Station's **Blue** and **Red**
buttons), field-relative driving turns the stick by it, and A sets the robot's
heading to it.

## Watching it in AdvantageScope

AdvantageScope opens with two tabs ready (set up by this project's
`advantagescope-layout.json`):

- **Field**: the robot on the field. Pick an auto, enable it, and watch it
  drive.
- **Swerve**: the four wheels. Red arrows are what each module is doing, blue
  are what it was asked to do.

If you rearrange the tabs, AdvantageScope keeps your layout. Underneath, the
values come from here:

The drivetrain logs with `Telemetry.log(...)`, which publishes under
`/Telemetry/Drivetrain/` in NetworkTables:

- `Pose`: where the robot is. Drag it onto a **2D Field** tab to see the robot
  move.
- `MeasuredVelocities` and `DesiredVelocities`: what each module is doing and
  what it was asked to do, as 2027 `SwerveModuleVelocity` structs.
- `MeasuredStates` and `DesiredStates`: the same values as
  `[angle, speed, ...]` number arrays. The **Swerve** tab uses these, because
  this version of AdvantageScope doesn't know the 2027 struct yet. The gap
  between the measured and desired arrows shows the motors catching up.
- `ChassisVelocities` and `Heading`.

## Autonomous

Pick a routine in the Driver Station's **Auto** tab, then enable **Auto**. Each
run starts from the same spot.

- **Drive forward 2 m**
- **Drive a square**: forward, left, back, right, without turning.
- **Spin while driving**: drives straight while spinning, which only swerve can
  do.

## How it works

### Command-based in one paragraph

A **subsystem** is a piece of the robot with its own motors; here there is one,
the `Drivetrain`. A **command** is an action that uses it
(`drivetrain.driveCommand(...)`, or `driveFor(...)` in the autos). A
**trigger** starts a command, here a button: `driver.b().onTrue(...)`. The
drivetrain also has a **default command**, the joystick driving, which runs
whenever no other command is using it. Every 20 ms, `Robot.robotPeriodic()`
runs the **CommandScheduler**, which calls the drivetrain's `periodic()`,
starts commands whose triggers fired, and runs one step of each running
command. `Commands.sequence(...)` runs commands one after another, which is how
the square auto is built.

### How the code fits together

- `subsystems/SwerveModule.java`: one module. On a real robot the motors would
  be motor controllers; here they are WPILib `DCMotorSim` physics models, with
  a PID controller for each.
- `subsystems/Drivetrain.java`: the four modules, `SwerveDriveKinematics`
  (robot speed to wheel speeds and back) and `SwerveDriveOdometry` (wheel
  motion to field position). In simulation it also works out the gyro heading
  from the wheels.
- `RobotContainer.java`: the controls and the autos (a `Selectable` published
  with `Tunables.publish`). **Start here** when you want to add a button or a
  routine.
- `Constants.java`: the robot's measurements, gearing and top speeds.

### One loop of driving

Every 20 ms, the drive command calls `Drivetrain.drive()`:

1. **Field-relative:** the stick says "go down the field". If the robot is
   turned, that isn't the robot's forward, so `toRobotRelative` rotates
   the request by the robot's heading, less `driverForward()`, into robot
   directions.
2. **Kinematics:** `toSwerveModuleVelocities` gives each wheel the robot's drive
   speed plus the extra speed from spinning (a corner far from the center moves
   faster when the robot turns). The result is four **module states**
   (`SwerveModuleVelocity`): a speed in m/s and an angle.
3. **Desaturate:** if any wheel would need more than the top speed, all four
   slow down by the same factor, so the robot still goes the right way.
4. **Each module:** `optimize` never turns a wheel more than 90°; it points the
   other way and spins backwards instead. `cosineScale` slows a wheel that is
   still turning. Then a feedforward plus PID sets the drive volts, and a PID
   sets the steer volts.

Then, in `periodic()`, **odometry** reads how far each wheel rolled and which
way it points, works out how the robot moved since the last loop (kinematics
the other way round), turns that into field directions with the gyro, and adds
it to the pose. The A button resets the pose's heading to 0, which is what
makes "forward" whichever way the robot faces now.

## Things to try

Each of these has a `TRY IT:` comment at the line to change.

- Lower `kMaxSpeedMetersPerSecond` in `Constants.java` and see how driving
  changes.
- Change the steer PID's `8.0` in `SwerveModule.java` to `1.0` or `30.0` and
  watch the module arrows in AdvantageScope.
- Add an auto that drives a triangle, in `configureAutos()` in
  `RobotContainer.java`.

## What's different from the 2026 version

Every change is marked in the code with a **`Changed in 2027:`** comment.
Search for it to see them all side by side with what 2026 used.

| 2026 | 2027 |
|------|------|
| Field origin in the blue corner, +x away from the blue wall | Origin at the field's center, +x toward the blue wall. The robot starts at (6.3, 0) facing 180°, and `Drivetrain.driverForward()` (180° on blue, 0° on red) keeps field-relative "forward" away from your wall |
| `frc.robot` package | `first.robot` (and `first.Main`, which now imports `Robot`) |
| `edu.wpi.first.wpilibj...` imports | `org.wpilib...` (`org.wpilib.framework`, `org.wpilib.simulation`, ...) |
| `edu.wpi.first.wpilibj2.command` | `org.wpilib.command2` |
| `edu.wpi.first.math...`, `DCMotor` in `...system.plant` | `org.wpilib.math...`, `DCMotor` in `org.wpilib.math.system`, `MathUtil` in `org.wpilib.math.util` |
| `Rotation2d.kZero` | `Rotation2d.ZERO` |
| `ChassisSpeeds` (`vxMetersPerSecond`, `vyMetersPerSecond`, `omegaRadiansPerSecond`) | `ChassisVelocities` (`vx`, `vy`, `omega`) |
| `SwerveModuleState` (`speedMetersPerSecond`, `angle`) | `SwerveModuleVelocity` (`velocity`, `angle`) |
| `ChassisSpeeds.fromFieldRelativeSpeeds(x, y, omega, heading)` | `velocities.toRobotRelative(heading)` |
| `ChassisSpeeds.discretize(speeds, dt)` | `velocities.discretize(dt)` |
| `toSwerveModuleStates()`, `toChassisSpeeds()` | `toSwerveModuleVelocities()`, `toChassisVelocities()` |
| `desaturateWheelSpeeds()` changes the array | `desaturateWheelVelocities()` returns it |
| `state.optimize(angle)`; `state.cosineScale(angle)` change the state | `velocity.optimize(angle).cosineScale(angle)` returns a new one |
| `odometry.getPoseMeters()` | `odometry.getPose()` |
| `LinearSystemId.createDCMotorSystem(...)` | `Models.angularPositionFromPhysicalConstants(...)` |
| `DCMotor.KvRadPerSecPerVolt` | `DCMotor.Kv` |
| `getAngularPositionRad()`, `getAngularVelocityRadPerSec()` | `getAngularPosition()`, `getAngularVelocity()` |
| `MathUtil.clamp` | Java's `Math.clamp` |
| `TimedRobot.kDefaultPeriod` | `TimedRobot.DEFAULT_PERIOD` |
| NetworkTables `StructPublisher` fields | `Telemetry.log("Drivetrain/Pose", value, struct)`, under `/Telemetry/` |
| `MeasuredStates` / `DesiredStates` as structs | `MeasuredVelocities` / `DesiredVelocities` structs, plus `MeasuredStates` / `DesiredStates` number arrays for AdvantageScope |
| `SendableChooser` + `SmartDashboard.putData` | `Selectable` + `Tunables.publish`; `addDefault` / `add` |
| Lesson names: `setModuleStates`, `getState`, `setDesiredState`, `getVelocityMetersPerSecond`, `xMetersPerSecond` ... | `setModuleVelocities`, `getVelocity`, `setDesiredVelocity`, `getWheelVelocity`, `vx` ... |
| Test mode, `testInit()` | Utility mode, `utilityStart()` |

The ideas (kinematics, module states, field-relative driving, odometry) are
exactly the same.
