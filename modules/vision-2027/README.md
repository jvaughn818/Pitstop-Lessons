# Vision: AprilTags and Pose Estimation (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**After lesson 2.** The swerve robot from Swerve Drive (2027), with a camera
on the front. A robot that only counts wheel turns slowly loses track of where it is.
**AprilTags**, the square barcodes around the field, let a camera say where
the robot really is, and a **pose estimator** blends that with odometry.

The camera is simulated, so this lesson needs no extra libraries. On a real
robot a Limelight or a PhotonVision coprocessor does the camera's job, and
the rest of the code stays the same. It runs on **Java 25**.

> WPILib 2027 is in beta (this project uses `2027.1-1.0-beta`, Beta 1). APIs may
> still change before the season release.

## What you'll learn

- Why **wheel odometry drifts**, and why it never fixes itself.
- How an **AprilTag camera** works out where the robot is from tags whose
  positions are known (the **field layout**), and what limits what it can see.
- How **`SwerveDrivePoseEstimator`** blends odometry with vision, and why each
  measurement needs the **timestamp** of its picture.
- What a **standard deviation** is, and how it tells the estimator how much to
  trust each measurement.

## How to read this project

Every command-based robot has the same shape. Read the files in this order;
each one has comments explaining how it works.

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        the lifecycle: runs the CommandScheduler every 20 ms
     └─ RobotContainer.java   builds the robot: subsystems, buttons, autos
         ├─ subsystems/Drivetrain.java     swerve drive + the pose estimator
         │   └─ subsystems/SwerveModule.java   one wheel (same as Swerve Drive)
         └─ subsystems/Vision.java         checks the camera, filters, sets trust
             └─ vision/SimulatedCamera.java    pretends to be a real camera
Constants.java       every number: the robot, the simulated world, the camera
```

1. **`RobotContainer.java`** first. It shows the whole robot: the drivetrain,
   the camera feeding it, the buttons and the autos.
2. **`subsystems/Vision.java`**: the code you'd write for a real camera. It
   rejects bad measurements and decides how much to trust the rest.
3. **`vision/SimulatedCamera.java`**: how a camera decides which tags it can
   see, and why its error grows with distance.
4. **`subsystems/Drivetrain.java`**: the pose estimator, and the simulated
   "true" robot that drifts away from what the wheels say.
5. **`Constants.java`**: the camera and trust numbers you'll change in
   *Things to try*.
6. **`subsystems/SwerveModule.java`**, **`Robot.java`** and **`Main.java`**:
   the same as in Swerve Drive. You rarely edit them.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

1. Click **Start**. The first build takes a minute.
2. Pick **Four laps** in the Driver Station's **Auto** tab and enable
   **Auto**.

AdvantageScope's **Field** tab shows three robots:

| On the field | What it is |
|--------------|------------|
| The robot | Where the robot **thinks** it is: odometry plus vision |
| Cyan ghost | Where the simulated robot **really** is |
| Orange ghost | Where **wheel odometry alone** thinks it is |
| Green lines | The AprilTags the camera can see right now |

Watch the orange ghost drift away from the cyan one, lap after lap. The robot
itself stays with the cyan ghost, and gets pulled back each time green lines
appear.

Then drive it yourself in **Teleop** (W A S D drives, ← → spins). The camera
looks forward. From the start it sees the two tags on the face of the blue
**hub** in front of you. Turn around and it sees the tags on the blue alliance
wall.

| Control | Gamepad | Keyboard |
|---------|---------|----------|
| Drive | Left stick | W A S D |
| Spin | Right stick left/right | ← → |
| Make the current direction "forward" | A | K |
| Switch field-relative / robot-relative | B | L |
| Tell the robot it's 1 m from where it is | X | J |

Press **X** while the camera can see tags: the robot jumps 1 m, then slides
back to the truth in under a second. Press it with no tags in view and
it stays wrong until the camera sees one.

## Why odometry drifts

The simulator gives the robot two problems real robots have:

- **Wheel slip.** The robot travels 97% of what its wheels report
  (`Constants.Sim.kWheelTraction`).
- **Carpet grain.** FRC carpet pushes the robot slightly toward the blue wall
  however it drives, 2 cm for every meter (`kCarpetDriftPerMeter`).

The wheels can't feel either, so odometry is off by a little more with every
meter driven. It never corrects itself. The gyro is accurate, so the heading
stays right; only the position drifts.

## How it works

### Command-based in one paragraph

A **subsystem** is a piece of the robot with its own job (`Drivetrain`,
`Vision`). A **command** is an action that uses one or more subsystems
(`driveFor(1.0, 0.0, 0.0, 1.5)`). A **trigger** starts a command, here a
button: `driver.x().onTrue(...)`. Every 20 ms, `Robot.robotPeriodic()` runs the
**CommandScheduler**, which calls each subsystem's `periodic()`, starts
commands whose triggers fired, and runs one step of each running command. The
drivetrain's **default command** drives with the sticks whenever nothing else
is using it. `Vision` has no motors and no commands: it is a subsystem so its
`periodic()` runs every loop and hands measurements to the drivetrain.

### The pieces

**The field layout.** An AprilTag is a printed square with an ID number. FIRST
publishes where every tag sits on the field: its x, y, height and the way it
faces. WPILib ships that list as a `Field` (in `org.wpilib.fields`) whose
`getTags()` are `FieldTag`s. A camera that
reads tag 10 and knows where tag 10 is can work backwards to where the camera,
and so the robot, must be.

**The camera** (`vision/SimulatedCamera.java`) checks every tag on the 2026
field (`Field.loadField(Fields.FRC_2026_REBUILT_WELDED)`). A tag is seen if
it is:

- in front of the camera, inside its 70° field of view;
- within 5 m;
- facing the camera, not seen edge-on or from behind.

For the tags it sees, it reports where the robot was, with an error that grows
with the **square** of the distance and shrinks with more tags. A real camera
works out the same thing from where the tags' corners land in its picture.

**The timestamp.** A camera's answer arrives about 40 ms after the picture was
taken. The robot has moved since then, so the measurement says *when* the
picture was taken, and the pose estimator compares it with where odometry
said the robot was at that moment.

**The Vision subsystem** (`subsystems/Vision.java`) does what your robot code
would with a real camera:

1. Throws away measurements that can't be right: here, any outside the
   field. A bad measurement drags the estimate off.
2. Decides how much to trust the rest (`trust()`): the further away and the
   fewer the tags, the less. This is a **standard deviation**, the error we
   expect, so bigger means trust it less. Heading gets a huge number, because
   the gyro is far better at heading than a camera.
3. Hands it to `Drivetrain.addVisionMeasurement`.

**The pose estimator** (`SwerveDrivePoseEstimator` in `Drivetrain`) replaces
`SwerveDriveOdometry`. It updates from the wheels and gyro every loop, like
odometry, and nudges the estimate toward each vision measurement in proportion
to how much it trusts it.

**Standard deviations, and why vision fixes drift.** A standard deviation is
the size of a typical error: about two measurements in three land within one
standard deviation of the truth. The estimator has one for odometry (WPILib's
default) and one for each vision measurement (from `trust()`). When the two
disagree it moves toward whichever it trusts more. Odometry's error is small
from one loop to the next but **adds up**: every slip stays in the total.
Vision's error is bigger on any one picture but **doesn't add up**: each
picture is a fresh look at the tags. So the estimator follows odometry over
short times (smooth) and is pulled back to vision over long times (no drift).

This simulated camera sees through things. A real one doesn't: the hub, other
robots and game pieces hide tags.

## Things to try

Each of these has a `TRY IT:` comment at the line to change.

- In `Constants.Vision`, set `kTrustMetersAt1m` to `0.001` (trust vision
  completely). The robot follows the camera's noise and jitters. Then try
  `10.0` (barely trust it): it drifts almost like the orange ghost. Find a
  value that is steady and still corrects.
- Pass `Timer.getTimestamp()` (now) instead of the picture's timestamp in
  `Vision.periodic`. Drive fast past the hub: the estimate now trails the
  cyan ghost, because each measurement is treated as newer than it is.
- Raise `kNoiseMetersAt1m` (`Constants.Vision`) to make a worse camera, then
  reject measurements where `averageDistanceMeters()` is over 3 m in
  `isPlausible` (`Vision.java`). Does it help?
- Add a second camera facing backwards in `Vision.java`: another
  `SimulatedCamera` with its own `Transform2d` (rotated 180°). You'll need to
  pass the transform into its constructor instead of using `kRobotToCamera`.
  The next lesson, **Vision: Two Cameras (2027)**, does exactly this.
- Set `kCarpetDriftPerMeter` to `0` and `kWheelTraction` to `1.0`
  (`Constants.Sim`). With a perfect simulator, does vision still help?

## What's different from the 2026 version

Every change is marked in the code with a **`Changed in 2027:`** comment.
Search for it to see them all side by side with what 2026 used.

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

The ideas (odometry, the camera, the pose estimator, standard deviations) are
exactly the same.
