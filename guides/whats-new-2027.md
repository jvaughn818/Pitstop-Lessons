# What's new in WPILib 2027 (SystemCore)

> For developers who know 2026 robot code: what changes for you in 2027, in
> calls and project structure. **As of WPILib 2027 Beta 1 (`2027.1-1.0-beta`,
> December 2026).** WPILib 2027 is in beta, so names can still change; Pitstop
> updates this page as WPILib releases. Every change listed here is used in a
> Pitstop lesson, named in each section, which builds and runs in simulation.
> The lessons that use PathPlannerLib, Phoenix 6 or REVLib stay on alpha 8
> until those libraries have Beta 1 builds; AdvantageKit's lesson is on Beta 1.

## At a glance

- **New controller, SystemCore,** replacing the roboRIO. It has several CAN
  buses, so CAN devices now say which bus they're on.
- **Java 25 and Gradle 9.** The GradleRIO plugin is `org.wpilib.GradleRIO`.
- **Every package moved:** `edu.wpi.first.*` → `org.wpilib.*`. Your own code
  moves from `frc.robot` to `first.robot`.
- **The command library is `org.wpilib.command2`**, a vendor library
  (`vendordeps/CommandsV2.json`) with the same commands and triggers. A new
  library, **Commands v3**, ships beside it and is still changing.
- **`Telemetry.log()` replaces hand-made NetworkTables publishers**, and
  **`Selectable` + `Tunables` replace `SendableChooser` + `SmartDashboard`**.
- **Math renames:** `ChassisSpeeds` → `ChassisVelocities`,
  `SwerveModuleState` → `SwerveModuleVelocity`, unit suffixes dropped from
  getters, and `Math.clamp` instead of `MathUtil.clamp`.
- **Mode functions start and end:** `autonomousInit()` is
  `autonomousStart()` and `autonomousExit()` is `autonomousEnd()` (likewise
  for teleop, disabled and simulation), and **Test mode is Utility mode**
  (`utilityStart()`).
- **The field's origin moved to its center,** and +x now points toward the
  **blue** wall: every field position is turned 180° from 2026's.

## Project and build

| 2026 | 2027 |
|------|------|
| roboRIO | SystemCore (`systemcore` deploy target, `getTargetTypeClass('Systemcore')`) |
| Java 17, Gradle 8.11 | Java 25, Gradle 9.4.1 |
| `id "edu.wpi.first.GradleRIO"` | `id "org.wpilib.GradleRIO" version "2027.1-1.0-beta"` |
| `projectYear` `2026` | `projectVersion` `2027.1-1` (`.wpilib/wpilib_preferences.json`) |
| `frc.robot.Main` | `first.Main`; the rest of the code in `first.robot` |
| `vendordeps/WPILibNewCommands.json` | `vendordeps/CommandsV2.json` |
| Vendordeps from the 2026 vendor-json-repo | 2027 builds, which declare `"wpilibVersion": "2027.1-1"` (alpha builds: `"wpilibYear": "2027_alpha7"`) |

Main now imports `Robot`, because they're in different packages.

See [Robot Starter (2027)](lesson:robot-starter-2027).

## Packages

Nearly every import changes. The usual moves:

| 2026 | 2027 |
|------|------|
| `edu.wpi.first.wpilibj.TimedRobot`, `RobotBase` | `org.wpilib.framework.TimedRobot`, `RobotBase` |
| `edu.wpi.first.wpilibj2.command.*` | `org.wpilib.command2.*` |
| `edu.wpi.first.wpilibj2.command.button.*` | `org.wpilib.command2.button.*` |
| `edu.wpi.first.math.geometry.*`, `kinematics.*` | `org.wpilib.math.geometry.*`, `org.wpilib.math.kinematics.*` |
| `edu.wpi.first.math.MathUtil` | `org.wpilib.math.util.MathUtil` |
| `edu.wpi.first.math.util.Units` | `org.wpilib.math.util.UnitConversions` (`Units` before Beta 1) |
| `edu.wpi.first.math.system.plant.DCMotor` | `org.wpilib.math.system.DCMotor` |
| `edu.wpi.first.math.Matrix`, `VecBuilder` | `org.wpilib.math.linalg.Matrix`, `VecBuilder` |
| `edu.wpi.first.wpilibj.Timer` | `org.wpilib.system.Timer` |
| `edu.wpi.first.wpilibj.DigitalInput` | `org.wpilib.hardware.discrete.DigitalInput` |
| `edu.wpi.first.wpilibj.Encoder`, `simulation.EncoderSim` | `org.wpilib.hardware.rotation.QuadratureEncoder`, `org.wpilib.simulation.QuadratureEncoderSim` |
| A gyro class (`ADXRS450_Gyro`, a vendor IMU) | SystemCore's built-in `org.wpilib.hardware.imu.OnboardIMU`, simulated by `OnboardIMUSim` |
| `edu.wpi.first.math.filter.Debouncer` | `org.wpilib.math.filter.Debouncer` |
| `edu.wpi.first.hal.HAL` | `org.wpilib.hardware.hal.HAL` |
| `edu.wpi.first.wpilibj.simulation.*` | `org.wpilib.simulation.*` |
| `edu.wpi.first.wpilibj.smartdashboard.Mechanism2d` | `org.wpilib.smartdashboard.Mechanism2d` |
| `edu.wpi.first.wpilibj.util.Color8Bit` | `org.wpilib.util.Color8Bit` |
| `edu.wpi.first.apriltag.*` | `org.wpilib.fields.*` |

See [Sensors (2027)](lesson:sensors-2027) for the encoder, gyro and limit
switch classes.

## Robot lifecycle and the Driver Station

| 2026 | 2027 |
|------|------|
| `autonomousInit()`, `teleopInit()`, `disabledInit()`, `simulationInit()` | `autonomousStart()`, `teleopStart()`, `disabledStart()`, `simulationStart()` |
| `autonomousExit()`, `teleopExit()`, `disabledExit()` | `autonomousEnd()`, `teleopEnd()`, `disabledEnd()` |
| Test mode, `testInit()` | Utility mode, `utilityStart()` |
| `DriverStation.isDisabled()` | `RobotState.isDisabled()` (`org.wpilib.driverstation`) |
| `DriverStation.reportError(...)` | `DriverStationErrors.reportError(...)` |
| `TimedRobot.kDefaultPeriod` | `TimedRobot.DEFAULT_PERIOD` |
| `Timer.getFPGATimestamp()` | `Timer.getTimestamp()` |
| `HAL.initialize(500, 0)` (in tests) | `HAL.initialize()` |
| `DriverStationSim.setAutonomous(true)` | `DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS)` |
| Xbox `back()` / `start()` | `view()` / `menu()` |

See [Mechanisms (2027)](lesson:mechanisms-2027) and
[Testing (2027)](lesson:testing-2027).

## Commands

The command-based structure is the same: subsystems, commands, triggers and
the `CommandScheduler`. Only the package changes, to `org.wpilib.command2`,
and it comes from `vendordeps/CommandsV2.json`. `Commands.sequence`,
`parallel`, `waitUntil`, `runOnce`, `onTrue` and the rest keep their names.

See [Robot Starter (2027)](lesson:robot-starter-2027) and
[Full Robot (2027)](lesson:full-robot-2027).

### Commands v3

WPILib 2027 also ships **Commands v3** (`org.wpilib.command3`,
`vendordeps/CommandsV3.json`), a new command library that sits beside v2, not
in place of it. A project uses one or the other; the two vendordeps refuse to
be installed together. The ideas are the same (only one command uses a
mechanism at a time, triggers start commands), but commands are written
differently:

| Commands v2 | Commands v3 |
|------|------|
| `SubsystemBase` with `periodic()` | `Mechanism`, with no `periodic()`; `Scheduler.getDefault().addPeriodic(...)` for logging and simulation |
| `runOnce(...).andThen(Commands.waitUntil(...))` | `run(coroutine -> { ...; coroutine.yield(); ... })`: plain code that pauses until the next loop |
| `Commands.sequence(a, b)` | `Command.sequence(a, b).named("...")`, or `coroutine.await(a); coroutine.await(b);` |
| `withName(...)` optional | `named(...)` required on every command |
| `CommandScheduler.getInstance().run()` | `Scheduler.getDefault().run()` |
| Auto in `autonomousStart()` | `RobotModeTriggers.autonomous().whileTrue(...)` |

v3's API is still changing from release to release, so **Pitstop's 2027 lessons
use Commands v2**, the library a ported 2026 project uses. We'll move the
lessons to Commands v3 once its API settles. To try it now,
[Commands v3 (2027)](lesson:commands-v3-2027) rewrites the Mechanisms lesson
with it, and
[Swerve Drive with Commands v3 (2027)](lesson:swerve-commands-v3-2027) the
Swerve Drive lesson. Both keep `TimedRobot`, so only the command library
changes. WPILib's own v3 template also uses op modes (`OpModeRobot`): each
Teleop and Auto routine is its own class, picked from the **Op mode** list
Pitstop's Driver Station shows for such a program.

## Telemetry and dashboards

| 2026 | 2027 |
|------|------|
| A `DoublePublisher` (or `StructPublisher`) field per value, `publisher.set(value)` | `Telemetry.log("Elevator/Height", value)` each loop |
| Struct values: `StructPublisher<Pose2d>` | `Telemetry.log("Drivetrain/Pose", pose, Pose2d.struct)` |
| Topics wherever you put them | under `/Telemetry/` in NetworkTables |
| `SmartDashboard.putData("Mechanism", mechanism)` once | `Telemetry.log("Mechanism", mechanism)` every loop |
| `SendableChooser<Command>` | `Selectable<Command>` (`org.wpilib.tunable`) |
| `setDefaultOption()` / `addOption()` | `addDefault()` / `add()` |
| `SmartDashboard.putData("Auto Choices", chooser)` | `Tunables.publish("Auto choices", chooser)` |

AdvantageScope reads `/Telemetry/` like any other NetworkTables data; point
your layouts at the `/Telemetry/...` keys.

See [Swerve Drive (2027)](lesson:swerve-drive-2027) and
[Mechanisms (2027)](lesson:mechanisms-2027).

## CAN and motor controllers

SystemCore has several CAN ports, so every CAN device names its bus with a
`CANPort` (`org.wpilib.hardware.bus.CANPort`, for example `CAN_S0`):

| 2026 | 2027 |
|------|------|
| `new TalonFX(id)` | `new TalonFX(id, new CANBus(CANPort.CAN_S0))` |
| `new SparkMax(id, MotorType.kBrushless)` | `new SparkMax(CANPort.CAN_S0, id, MotorType.kBrushless)` |
| REVLib readings are `double`s | `Signal`s, read with `.get()` |
| REVLib conversion factors | removed: the SPARK MAX works in motor rotations and RPM |

Configuration objects, Motion Magic and MAXMotion work as in 2026. In
simulation, MAXMotion needs `allowedProfileError` set (REVLib 2026 does too).

See [Motor Controllers (2027)](lesson:motor-controllers-2027).

## Math, kinematics and simulation

| 2026 | 2027 |
|------|------|
| `ChassisSpeeds` (`vxMetersPerSecond`, ...) | `ChassisVelocities` (`vx`, `vy`, `omega`) |
| `ChassisSpeeds.fromFieldRelativeSpeeds(x, y, omega, heading)` | `new ChassisVelocities(x, y, omega).toRobotRelative(heading)` |
| `ChassisSpeeds.discretize(speeds, dt)` | `velocities.discretize(dt)` |
| `SwerveModuleState` (`speedMetersPerSecond`) | `SwerveModuleVelocity` (`velocity`) |
| `toSwerveModuleStates()` / `toChassisSpeeds()` | `toSwerveModuleVelocities()` / `toChassisVelocities()` |
| `desaturateWheelSpeeds()` changes the array | `desaturateWheelVelocities()` returns a new one |
| `state.optimize()` / `cosineScale()` change the state | return a new value to keep |
| `odometry.getPoseMeters()` | `odometry.getPose()` |
| `Rotation2d.kZero`, `kCCW_90deg` | `Rotation2d.ZERO`, `CCW_90DEG` |
| `translation.getAngle()` | returns `Optional<Rotation2d>` (a zero-length vector has no direction) |
| `pose.exp(twist)` | `pose.plus(twist.exp())` |
| `MathUtil.clamp` | Java's `Math.clamp` |
| `DCMotor.KtNMPerAmp`, `rOhms`, `KvRadPerSecPerVolt` | `Kt`, `R`, `Kv` (same units) |
| `DCMotor.getNEO()` | `getNeo()`, like `getNeo550()` and `getNeoVortex()` (renamed in Beta 1) |
| `LinearSystemId.create...` | `Models....` (for example `Models.angularPositionFromPhysicalConstants`; `singleJointedArmFromPhysicalConstants` before Beta 1) |
| `Trajectory`, `TrajectoryGenerator.generateTrajectory()` | `DrivetrainSplineTrajectory`, `DrivetrainSplineTrajectoryGenerator.generate()` |
| `trajectory.sample(t).poseMeters`, `getTotalTimeSeconds()` | `trajectory.sampleAt(t).pose`, `duration()` |
| `ElevatorSim.getPositionMeters()`, `SingleJointedArmSim.getAngleRads()` | `getPosition()`, `getAngle()` |
| `DCMotorSim.getAngularPositionRad()`, `getAngularVelocityRadPerSec()` | `getAngularPosition()`, `getAngularVelocity()` |
| `sim.getCurrentDrawAmps()` | `getMotorCurrent()` and `getSupplyCurrent()` (`getCurrentDraw()` before Beta 1) |

Units didn't change: the suffixes went, the meters and radians stayed.

See [Swerve Drive (2027)](lesson:swerve-drive-2027),
[Swerve Paths (2027)](lesson:swerve-paths-2027) and
[Full Robot (2027)](lesson:full-robot-2027).

## Vision and fields

| 2026 | 2027 |
|------|------|
| `AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField)` | `Field.loadField(Fields.FRC_2026_REBUILT_WELDED)` (`org.wpilib.fields`) |
| `AprilTag` and its `pose` field | `FieldTag` and `getPose()` |
| Origin in the blue alliance's corner, +x away from the blue wall | Origin at the field's center, +x toward the blue wall |

### Field coordinates

WPILib 2027 measures the field from its center, with +x pointing toward the
blue alliance wall and +y to the left of someone looking along +x. That is
2026's field turned 180°, and WPILib's AprilTag layouts moved with it, so tag
1 of the 2026 field went from (11.88, 7.42) to (−3.61, −3.39). Nothing warns
you: a pose is just numbers, so 2026 positions in 2027 code put the robot in
the wrong place.

To move a 2026 position, with the field 16.54 m long and 8.07 m wide:

- x becomes 8.27 − x, and y becomes 4.03 − y;
- a heading becomes the heading + 180°.

A robot 2 m out from the blue wall, halfway across and facing red, was
(2.0, 4.0) at 0° and is now about (6.3, 0.0) at 180°.

For a blue driver, "forward", away from their own wall, is now the field's −x,
so field-relative driving needs to know the alliance. The 2027 swerve lessons
have `Drivetrain.driverForward()`: 180° on blue and 0° on red, from
`MatchState.getAlliance()` (was `DriverStation.getAlliance()`). Field-relative
driving turns the stick by it, and resetting the heading sets the robot to it.
Paths are in field coordinates, so they skip it. See
[Swerve Drive (2027)](lesson:swerve-drive-2027) and
[Swerve Paths (2027)](lesson:swerve-paths-2027).

In AdvantageScope, Pitstop's 2027 lessons use the **2026 (2027 WPILib)**
field, which is the 2026 field read with the center origin.
[PathPlanner Autos (2027)](lesson:pathplanner-autos-2027) still uses the
2026 coordinates: it stays on alpha 8 until PathPlannerLib has a 2027 build.

See [Vision (2027)](lesson:vision-2027) and
[Vision: Two Cameras (2027)](lesson:vision-cameras-2027).

## Vendor libraries

Checked by building and running each in simulation. AdvantageKit, Phoenix 6,
REVLib and PhotonLib have Beta 1 builds; PathPlannerLib has none yet, so
PathPlanner Autos (2027) is still on alpha 8:

| Library | 2027 build | Status |
|---------|------------|--------|
| CTRE Phoenix 6 | 27.0.0-beta-1 (Beta 1) | Works: devices take a `CANBus` |
| REVLib | 2027.0.0-beta-1 (Beta 1) | Works: `CANPort` constructor, `Signal` readings; in simulation `SparkSim.iterate(velocity, position)` returns the applied voltage (was `iterate(rpm, volts, dt)` plus `getAppliedOutput()`), and the encoder is `getRelativeEncoderSim()` |
| PathPlannerLib | 2027.0.0-alpha-4.1 (`PathplannerLibSystemCoreAlpha.json`) | Works: `ChassisVelocities`, `buildAutoChooser()` returns a `Selectable` |
| AdvantageKit | 27.0.0-beta-1 (Beta 1) | Works, replay included: `LoggedDashboardChooser` is gone (publish a `Selectable` with `Tunables.publish`, which AdvantageKit logs for replay), the `@AutoLog` processor is `akit-processor` (was `akit-autolog`), and logs are compressed `.wpilogxz` unless the writer has `.withNoCompression()` |
| PhotonLib | v2027.0.0-beta-1 (Beta 1) | Works on x86-64 (no Linux arm64 build): needs WPILib's `CameraServer.json` and `AprilTag.json` vendordeps; `PhotonPoseEstimator(field, robotToCamera)` and `VisionSystemSim.addAprilTags(field)` take a `Field` (was an `AprilTagFieldLayout`) |

See [PathPlanner Autos (2027)](lesson:pathplanner-autos-2027),
[Motor Controllers (2027)](lesson:motor-controllers-2027),
[Logging and Replay with AdvantageKit (2027)](lesson:advantagekit-2027) and
[Vision: PhotonVision (2027)](lesson:vision-photonvision-2027).

## Moving a 2026 project

1. Update `build.gradle` (plugin id and version, Java 25), the Gradle wrapper
   (9.4.1) and `projectYear` (now `projectVersion`). Starting from
   [Robot Starter (2027)](lesson:robot-starter-2027)'s files is easiest.
2. Move `frc/robot` to `first/robot` and change `Main`'s package to `first`.
3. Swap `WPILibNewCommands.json` for `CommandsV2.json`, and each vendordep for
   its 2027 build.
4. Fix the imports with the **Packages** table, then the renames the compiler
   reports, using the tables above.
5. Replace publishers with `Telemetry.log()` and the auto chooser with
   `Selectable` + `Tunables.publish()`.
6. Move every field position to the center origin (see **Field coordinates**),
   and make field-relative driving use your alliance's forward.

Every 2027 lesson marks each of these changes in its code with a
`Changed in 2027:` comment, next to the 2026 name.
