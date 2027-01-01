# Vision: PhotonVision (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**After Vision (2027).** The same swerve robot, pose estimator and drifting
odometry, but the camera code is now what most FRC teams run:
**PhotonVision**. A PhotonVision coprocessor (a small computer with a camera)
finds the AprilTags and sends the results to the robot; **PhotonLib**, its
robot-side library, reads them and works out where the robot is.

There's no coprocessor here, so PhotonLib's own **camera simulator** plays
its part. It works out what a real camera would see from where the robot really
is, then sends the same kind of results over NetworkTables. Everything in
`subsystems/Vision.java` is the code you'd deploy to a real robot. It runs on
**Java 25**.

> WPILib 2027 is in beta (this project uses `2027.1-1.0-beta`, Beta 1), and so
> is PhotonLib (`v2027.0.0-beta-1`). APIs may still change before the season
> release. PhotonLib has no Linux arm64 build, so this lesson builds but
> doesn't simulate on an arm64 server.

## What you'll learn

- How a robot reads a PhotonVision camera: **`PhotonCamera`**, and every
  result it has sent since the last loop (`getAllUnreadResults()`).
- How **`PhotonPoseEstimator`** turns a result into a robot pose, using the
  field layout and where the camera is mounted (a **`Transform3d`**: position,
  height and tilt).
- Why **several tags at once** (PhotonVision's *multi-tag* result) are far
  more trustworthy than one, and what **pose ambiguity** means for a single
  tag.
- How to filter results and set **standard deviations** before handing them to
  `SwerveDrivePoseEstimator`, as in Vision (2027).

## How to read this project

Every command-based robot has the same shape. Read the files in this order;
each one has comments explaining how it works. If you've done Vision (2027),
start with `Vision.java`, `VisionSim.java` and `Constants.Vision`: they are
what changed.

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        the lifecycle: runs the CommandScheduler every 20 ms
     └─ RobotContainer.java   builds the robot: subsystems, buttons, autos
         ├─ subsystems/Drivetrain.java     swerve drive + the pose estimator
         │   └─ subsystems/SwerveModule.java   one wheel (same as Swerve Drive)
         └─ subsystems/Vision.java         PhotonCamera + PhotonPoseEstimator
             └─ vision/VisionSim.java          PhotonLib's camera simulator
Constants.java       every number: the robot, the simulated world, the camera
vendordeps/          photonlib.json, plus WPILib's CameraServer.json and
                     AprilTag.json, which PhotonLib needs
```

1. **`subsystems/Vision.java`**: the real-robot code. Read every result, pick
   multi-tag or single-tag, reject bad results, set the trust, hand it on.
2. **`Constants.java`** (`Constants.Vision`): the camera's name, where it is
   mounted, what kind of camera the simulator pretends to be, and the trust
   numbers.
3. **`vision/VisionSim.java`**: PhotonLib's simulator. It only runs in
   simulation; on a real robot the coprocessor does this job.
4. **`RobotContainer.java`**: the whole robot: drivetrain, camera, buttons and
   autos.
5. **`subsystems/Drivetrain.java`**: the pose estimator, and the simulated
   "true" robot that drifts away from what the wheels say.
6. **`subsystems/SwerveModule.java`**, **`Robot.java`** and **`Main.java`**:
   the same as in Swerve Drive. You rarely edit them.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

1. Click **Start**. The first build takes a minute.
2. Pick **Four laps** in the Driver Station's **Auto** tab and enable
   **Auto**.

> Right after Start, the console may show a few warnings before the camera
> settles. They're harmless:
>
> - **"Watchdog not fed within 0.020000s"** and **"CommandScheduler loop
>   overrun"**, followed by a list of timings with `Vision.periodic()` in it:
>   the simulated camera's first few frames take longer than one 20 ms loop
>   while it warms up. They stop within a second or two.
> - **"PhotonVision coprocessor at path /photonvision/front is not sending new
>   data."**: printed once, before the simulated camera's first frame.

AdvantageScope's **Field** tab shows three robots:

| On the field | What it is |
|--------------|------------|
| The robot | Where the robot **thinks** it is: odometry plus vision |
| Cyan ghost | Where the simulated robot **really** is |
| Orange ghost | Where **wheel odometry alone** thinks it is |
| Green lines | The AprilTags in the camera's latest picture |

Watch the orange ghost drift away lap after lap while the robot stays with the
cyan one.

Then drive it yourself in **Teleop** (W A S D drives, ← → spins). The camera
looks forward, tilted up a little. From the start it sees the tags on the
blue **hub** in front of you; turn around and it sees the blue alliance wall.

| Control | Gamepad | Keyboard |
|---------|---------|----------|
| Drive | Left stick | W A S D |
| Spin | Right stick left/right | ← → |
| Make the current direction "forward" | A | K |
| Switch field-relative / robot-relative | B | L |
| Tell the robot it's 1 m from where it is | X | J |

Press **X** while the camera can see tags: the robot jumps 1 m, then slides
back to the truth in about a second.

PhotonLib also publishes what it sees under `/photonvision/front` in
NetworkTables, just as a real coprocessor does. Open AdvantageScope's
NetworkTables sidebar to look; `/Telemetry/Vision/Strategy` says which kind of
estimate each result used.

## How it works

### The coprocessor and the robot

On a real robot the work is split in two:

- **The coprocessor** runs PhotonVision. For each picture it finds the tags,
  measures where their corners are, and (with two or more tags) solves for
  where the camera must be. It sends the result over NetworkTables, with the
  time the picture was taken.
- **The robot** runs PhotonLib. `PhotonCamera` reads those results;
  `PhotonPoseEstimator` turns each into a robot pose; your code filters it and
  hands it to the drivetrain's pose estimator.

In this lesson `VisionSim` (PhotonLib's `VisionSystemSim`) plays the
coprocessor. It knows where the robot really is, works out where each tag's
corners would land in a 960×720 picture (with a little pixel noise), and
publishes the result to the same NetworkTables entries. `Vision` can't tell the
difference.

### The camera's mounting

`Constants.Vision.kRobotToCamera` is a **`Transform3d`**: 0.3 m forward, 0.25 m
up, tilted 15° up. PhotonLib needs all of it: the pose it solves for is the
**camera's**, and it moves that back to the robot's center through this
transform. A mounting that's wrong by a few centimeters or degrees moves every
estimate by the same mistake. On a real robot, measure it carefully.

### Multi-tag and single-tag

`Vision.handle()` asks for an estimate two ways:

1. **`estimateCoprocMultiTagPose`**: when the picture has two or more tags,
   PhotonVision solves using all their corners together. That's hard to get
   wrong, so it's trusted most (`kMultiTagTrustMeters`).
2. **`estimateLowestAmbiguityPose`**: with one tag, use the tag PhotonVision
   is surest about. A single square seen nearly face-on can look almost the
   same from two places: that's **ambiguity**, scored 0 (sure) to 1 (can't
   tell). Results above `kMaxAmbiguity`, and single tags further than 4 m, are
   thrown away; the rest get less trust (`kSingleTagTrustMeters`).

The trust also grows with distance squared, as in Vision (2027). The heading
gets a huge standard deviation, because the gyro is far better at heading than
a camera.

### Every result, with its timestamp

The camera takes 30 pictures a second; the robot runs 50 loops a second. So
`getAllUnreadResults()` returns zero, one or two results each loop, and
`Vision` uses them all. Each carries the time its picture was taken, which the
pose estimator uses to line it up with where odometry said the robot was then.

### Why odometry drifts

The simulator gives the robot two problems real robots have:

- **Wheel slip.** The robot travels 97% of what its wheels report
  (`Constants.Sim.kWheelTraction`).
- **Carpet grain.** FRC carpet pushes the robot slightly toward the blue wall
  however it drives, 2 cm for every meter (`kCarpetDriftPerMeter`).

The wheels can't feel either, so odometry is off by a little more with every
meter driven. Vision fixes it: each picture is a fresh look at the tags, so its
error doesn't add up.

PhotonLib's simulator, like the one in Vision (2027), sees through things. A
real camera doesn't: the hub, other robots and game pieces hide tags.

## Things to try

Each of these has a `TRY IT:` comment at the line to change.

- Get the camera's tilt wrong: make the pitch in `kRobotToCamera` `+15°`
  (pointing at the floor). It sees far fewer tags, and the poses it reports
  are off. Then fix it and move the camera 10 cm left in the transform without
  telling the simulator. Every estimate shifts.
- Raise `kAverageErrorPixels` to `1.5` (a badly calibrated camera). The green
  lines and the robot jitter, worst with one far tag. Lower
  `kMaxSingleTagDistanceMeters` until it settles.
- Set `kSingleTagTrustMeters` to `0.1`, the same as multi-tag. Drive past the
  hub with one tag in view and watch the robot jump.
- In `Vision.handle()`, replace `estimateLowestAmbiguityPose` with
  `estimateClosestToCameraHeightPose`, another of PhotonLib's single-tag
  strategies, and compare.
- Add a second camera, as in **Vision: Two Cameras (2027)**: another
  `PhotonCamera` with its own name, `Transform3d` and `PhotonPoseEstimator`,
  and another `PhotonCameraSim` in `VisionSim`.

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
| `AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField)`, `layout.getTagPose(id)` | `Field.loadField(Fields.FRC_2026_REBUILT_WELDED)` (`org.wpilib.fields`), `field.getTagPose(id)` |
| PhotonLib 2026 (`v2026.x`): `PhotonPoseEstimator`, `VisionSystemSim.addAprilTags` take an `AprilTagFieldLayout` | PhotonLib `v2027.0.0-beta-1`: they take a `Field`, and every geometry type is WPILib 2027's `org.wpilib.math` |
| `photonlib.json` alone | also `CameraServer.json` and `AprilTag.json`, which are WPILib vendordeps in 2027 and PhotonLib requires |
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
