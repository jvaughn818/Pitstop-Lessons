# Vision: Two Cameras (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**After Vision (2027).** The same swerve robot and pose estimator, now with a
**second camera** on the back. One camera only sees the tags it faces; turn
away from them and the robot is back to drifting odometry. Most competition
robots carry two to four cameras for exactly this reason. You'll see how each
camera is placed on the robot, how their measurements are combined, and why
each camera gets its own trust.

The cameras are simulated, so this lesson needs no extra libraries. On a real
robot each one would be a Limelight or a PhotonVision camera, and the rest of
the code stays the same. It runs on **Java 25**.

> WPILib 2027 is in beta (this project uses `2027.1-1.0-beta`, Beta 1). APIs may
> still change before the season release.

## What you'll learn

- How a camera's place on the robot is described by a **`Transform2d`**
  (forward, left, and which way it faces), and how the code turns "where the
  robot is" into "where the camera is".
- How the **pose estimator** combines measurements from several cameras: each
  one goes in on its own, with its own timestamp, weighted by its own trust.
- Why a worse camera should get **less trust**, and what happens if it
  doesn't.
- How to write the camera code once and run it for any number of cameras, with
  a small **record** and a loop.

## How to read this project

Every command-based robot has the same shape. Read the files in this order;
each one has comments explaining how it works. If you've done Vision (2027),
start with `Vision.java` and `Constants.Vision`: they are what changed.

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        the lifecycle: runs the CommandScheduler every 20 ms
     └─ RobotContainer.java   builds the robot: subsystems, buttons, autos
         ├─ subsystems/Drivetrain.java     swerve drive + the pose estimator
         │   └─ subsystems/SwerveModule.java   one wheel (same as Swerve Drive)
         └─ subsystems/Vision.java         both cameras: filter, trust, hand on
             └─ vision/SimulatedCamera.java    one camera, wherever it is mounted
Constants.java       every number: the robot, the simulated world, both cameras
```

1. **`RobotContainer.java`** first. It shows the whole robot: the drivetrain,
   the cameras feeding it, the buttons and the autos (including **Turn
   around, then four laps**, which makes the back camera do the work).
2. **`subsystems/Vision.java`**: the list of cameras, and the loop that checks
   each one, filters it, sets its trust and hands it to the drivetrain.
3. **`Constants.java`** (`Constants.Vision`): where each camera sits, how good
   it really is, and how much the code trusts it.
4. **`vision/SimulatedCamera.java`**: how one camera, given its place on the
   robot, decides which tags it can see.
5. **`subsystems/Drivetrain.java`**: the pose estimator, and the simulated
   "true" robot that drifts away from what the wheels say.
6. **`subsystems/SwerveModule.java`**, **`Robot.java`** and **`Main.java`**:
   the same as in Swerve Drive. You rarely edit them.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

1. Click **Start**. The first build takes a minute.
2. Pick **Turn around, then four laps** in the Driver Station's **Auto** tab
   and enable **Auto**.

AdvantageScope's **Field** tab shows:

| On the field | What it is |
|--------------|------------|
| The robot | Where the robot **thinks** it is: odometry plus both cameras |
| Cyan ghost | Where the simulated robot **really** is |
| Orange ghost | Where **wheel odometry alone** thinks it is |
| Green lines | The AprilTags the **front** camera can see right now |
| Magenta lines | The AprilTags the **back** camera can see right now |

The robot turns its back to the blue hub, then drives laps. The front camera
now faces away, so the magenta lines (the back camera) keep the robot on the
cyan ghost while the orange one drifts. Run **Four laps** too: there the green
lines do the work, and both colors show up as the robot passes the hub's side.

Then drive it yourself in **Teleop** (W A S D drives, ← → spins). Spin slowly
in place and watch the colors swap: almost every heading has one camera on a
tag. Graph `/Telemetry/Vision/CamerasUsed` (0, 1 or 2) to see it.

| Control | Gamepad | Keyboard |
|---------|---------|----------|
| Drive | Left stick | W A S D |
| Spin | Right stick left/right | ← → |
| Make the current direction "forward" | A | K |
| Switch field-relative / robot-relative | B | L |
| Tell the robot it's 1 m from where it is | X | J |

Press **X**: the robot jumps 1 m, then slides back to the truth, whichever way
it faces, as long as either camera sees a tag.

## How it works

### Command-based in one paragraph

A **subsystem** is a piece of the robot with its own job (`Drivetrain`,
`Vision`). A **command** is an action that uses one or more subsystems
(`driveFor(1.0, 0.0, 0.0, 1.5)`). A **trigger** starts a command, here a
button: `driver.x().onTrue(...)`. Every 20 ms, `Robot.robotPeriodic()` runs the
**CommandScheduler**, which calls each subsystem's `periodic()`, starts
commands whose triggers fired, and runs one step of each running command.
`Vision` has no motors and no commands: it is a subsystem so its `periodic()`
runs every loop and hands measurements to the drivetrain.

### Where a camera is: `Transform2d`

Each camera has a **robot-to-camera transform** in `Constants.Vision`:
how far forward and left of the robot's center it sits, and which way it
faces compared with the robot's front.

| Camera | Transform | Meaning |
|--------|-----------|---------|
| Front | `(0.3, 0.0, 0°)` | 0.3 m ahead of center, facing forward |
| Back | `(-0.3, 0.0, 180°)` | 0.3 m behind center, facing backward |

`robotPose.transformBy(robotToCamera)` gives the camera's own pose on the
field: it moves along the robot's axes (so "forward" turns with the robot) and
adds the camera's turn. The simulated camera uses it to decide what it can
see. A real camera's software does the opposite: it measures where the
**camera** is from the tags and undoes the same transform to report where the
**robot** is. That's why the transform has to be measured carefully on a real
robot: a camera that's really 5° off makes every measurement wrong.

### Combining cameras

`Vision.java` keeps a `List` of `Camera` records, each holding a name, the
camera and its trust. Every loop it runs the same steps for each one: get a
measurement, reject it if it can't be right, work out its standard deviation,
and call `drivetrain.addVisionMeasurement(pose, timestamp, stdDevs)`.

The cameras never compare notes. The **pose estimator** does the combining:
every measurement, from either camera, nudges the estimate toward it in
proportion to how much it's trusted, at the moment its picture was taken. Two
measurements in one loop are simply two nudges. When both cameras see tags
the estimate settles faster and jitters less, because two independent looks
average out each other's noise.

### Each camera's own trust

The back camera here is a cheaper one (`kBackNoiseMetersAt1m` is 0.05 against
the front's 0.03). If the code trusted both the same, every back-camera
measurement would pull the estimate around more than it deserves. So each
camera has its own `trust...MetersAt1m`, and `trust()` scales it by distance
squared and tag count as before. On a real robot you'd find these numbers by
logging each camera's estimate against a known position.

## Things to try

Each of these has a `TRY IT:` comment at the line to change.

- Delete the `"Back"` camera in `Vision.java` and run **Turn around, then
  four laps**. With only the front camera facing away, the robot drifts with
  the orange ghost until it turns back toward a tag.
- Make the back camera a **side camera** in `Constants.Vision`:
  `new Transform2d(0.0, 0.3, Rotation2d.fromDegrees(90.0))` (0.3 m left,
  facing left). Spin in place: which headings now have no camera on a tag?
- Make the back camera much worse (`kBackNoiseMetersAt1m` = `0.15`) but leave
  its trust at `0.08`. The estimate twitches whenever only the back camera sees
  tags. Then raise `kBackTrustMetersAt1m` until it calms down.
- In `isPlausible` (`Vision.java`), reject measurements where
  `averageDistanceMeters()` is over 3 m. Graph each camera's `Accepted` topic:
  which one loses the most?

## What's different from the 2026 version

This lesson only exists for 2027. If you learned the 2026 API, every place
where it differs is marked in the code with a **`Changed in 2027:`**
comment, the same as in Vision (2027):

| 2026 | 2027 |
|------|------|
| Field origin in the blue corner, +x away from the blue wall | Origin at the field's center, +x toward the blue wall. The robot starts at (6.3, 0) facing 180°, and `Drivetrain.driverForward()` (180° on blue, 0° on red) keeps field-relative "forward" away from your wall |
| Outside the field: `0 <= x <= length`, `0 <= y <= width` | `abs(x) <= length / 2`, `abs(y) <= width / 2` (`Vision.isPlausible`) |
| `frc.robot` package | `first.robot` (and `first.Main`) |
| `edu.wpi.first.wpilibj...` / `edu.wpi.first.math...` imports | `org.wpilib...` (`org.wpilib.framework`, `org.wpilib.math`, `org.wpilib.system`, ...) |
| `edu.wpi.first.wpilibj2.command` | `org.wpilib.command2` |
| `AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField)` | `Field.loadField(Fields.FRC_2026_REBUILT_WELDED)` (`org.wpilib.fields`) |
| `AprilTag`, `tag.pose` | `FieldTag`, `tag.getPose()` |
| `Translation2d.getAngle()` returns a `Rotation2d` | returns an `Optional`, so the camera uses its own `directionOf()` with `Math.atan2` |
| `Timer.getFPGATimestamp()` | `Timer.getTimestamp()` (`org.wpilib.system.Timer`) |
| `Matrix`, `VecBuilder` in `edu.wpi.first.math` | `org.wpilib.math.linalg` |
| NetworkTables `StructPublisher` fields | `Telemetry.log("Drivetrain/Pose", value, Pose2d.struct)`, under `/Telemetry/` |
| `SendableChooser` + `SmartDashboard.putData` | `Selectable` + `Tunables.publish`; `addDefault` / `add` |
| `ChassisSpeeds`, `fromFieldRelativeSpeeds(...)` | `ChassisVelocities`, `toRobotRelative(heading)` |
| `speeds.vxMetersPerSecond` ... | `velocities.vx`, `vy`, `omega` |
| static `ChassisSpeeds.discretize(speeds, dt)` | `velocities.discretize(dt)` |
| `SwerveModuleState`, `speedMetersPerSecond` | `SwerveModuleVelocity`, `velocity` |
| `toSwerveModuleStates`, `toChassisSpeeds` | `toSwerveModuleVelocities`, `toChassisVelocities` |
| `desaturateWheelSpeeds` (changes the array) | `desaturateWheelVelocities` (returns it) |
| `state.optimize()`, `cosineScale()` change the state | return a new value: `velocity.optimize(a).cosineScale(a)` |
| `setModuleStates`, `setDesiredState`, `getState`, `getDesiredState`, `getVelocityMetersPerSecond` | `setModuleVelocities`, `setDesiredVelocity`, `getVelocity`, `getDesiredVelocity`, `getWheelVelocity` |
| Parameters `xMetersPerSecond`, `xMps`, ... | `vx`, `vy`, `omega` |
| `odometry.getPoseMeters()` | `odometry.getPose()` |
| `truePose.exp(twist)` | `truePose.plus(twist.exp())` |
| `LinearSystemId.createDCMotorSystem` | `Models.angularPositionFromPhysicalConstants` |
| `getAngularPositionRad()`, `getAngularVelocityRadPerSec()` | `getAngularPosition()`, `getAngularVelocity()` |
| `DCMotor.KvRadPerSecPerVolt` | `DCMotor.Kv` |
| `MathUtil.clamp` | Java's `Math.clamp` |
| `Rotation2d.kZero` | `Rotation2d.ZERO` |
| `TimedRobot.kDefaultPeriod` | `TimedRobot.DEFAULT_PERIOD` |
| `SwerveModuleState` structs read by AdvantageScope's Swerve tab | also logged as `[angle, speed, ...]` arrays (`toAngleSpeedArray`) |
| Test mode, `testInit()` | Utility mode, `utilityStart()` |

The ideas (odometry, cameras, transforms, the pose estimator, standard
deviations) are exactly the same in both years.
