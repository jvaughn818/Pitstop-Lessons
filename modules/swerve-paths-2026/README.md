# Swerve Paths (2026)

> Owner: **Pitstop** · Author: **jvaughn818**

**Lesson 2.** The swerve robot from *Swerve Drive* now drives smooth, curved
paths in autonomous. You'll see how a path is generated, how the robot
follows it, and how to tune the follower by watching AdvantageScope.

## What you'll learn

- How a **trajectory** is made: a smooth curve through waypoints, with a speed
  planned for every moment so the robot never goes faster than you allow.
- How a robot **follows** a trajectory: **feedforward** (drive the path's own
  speed) plus **feedback** (a PID correction toward the path).
- Why swerve's **heading** is separate from the path's direction, and how a
  third PID controls it.
- How to tune a follower by watching the **ghost** robot in AdvantageScope.

## How to read this project

Every command-based robot has the same shape. Read the files in this order;
each one has comments explaining how it works.

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        the lifecycle: runs the CommandScheduler every 20 ms
     └─ RobotContainer.java   builds the robot: the drivetrain, buttons, and the paths
         ├─ commands/FollowPath.java     follows one trajectory: feedforward + PID
         └─ subsystems/Drivetrain.java   the swerve drive: kinematics, odometry, telemetry
             └─ subsystems/SwerveModule.java   one wheel: drive and steer motors
Constants.java       every number that describes the robot, in one place
```

1. **`RobotContainer.java`** first. `configureAutos()` lists the paths, and
   `followPath()` turns waypoints into a trajectory.
2. **`commands/FollowPath.java`**: the heart of the lesson. How a command
   follows a trajectory, one 20 ms step at a time.
3. **`Constants.java`**: the `Path` section holds the speed limits and the
   follower's gains you'll change in *Things to try*.
4. **`subsystems/Drivetrain.java`**: the same swerve drive as lesson 1, plus
   the path telemetry (`showPath`, `showPathTarget`).
5. **`subsystems/SwerveModule.java`**: one module's own feedforward and PID.
6. **`Robot.java`** and **`Main.java`**: the same in almost every project. You
   rarely edit them.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

1. Click **Start**. The first build takes a minute.
2. In the Driver Station, open its **Auto** tab and pick one of the paths
   listed under *The autos*. Leave the **PathPlanner** tab alone for this
   lesson: these paths are written in Java, and the "Example" path
   PathPlanner offers isn't part of this project, so running it does
   nothing. PathPlanner gets its own lesson.
3. Choose **Auto** and click **Enable**.

Teleop still drives like lesson 1 (W A S D to drive, ← → to spin).

AdvantageScope opens on the **Field** tab showing:

- the **robot** where odometry thinks it is,
- the **path** (orange line) it is following, and
- a green **ghost** robot where the path says it should be right now.

The gap between the ghost and the robot is the tracking error.

## The autos

- **S-curve**: an S through two points, facing forward the whole way.
- **S-curve facing left**: the same path, but the robot turns to face left
  and drives it sideways. Only a holonomic drive like swerve can do this.
- **There and back**: out along the top and back along the bottom, driving
  backwards on the way home.

## How it works

### Command-based in one paragraph

A **subsystem** is a piece of the robot with its own motors (`Drivetrain`). A
**command** is an action that uses one or more subsystems (`FollowPath`). The
drivetrain has a **default command**, joystick driving, that runs whenever no
other command needs it. Every 20 ms, `Robot.robotPeriodic()` runs the
**CommandScheduler**, which calls each subsystem's `periodic()`, starts
commands whose triggers fired, and runs one step (`execute()`) of each running
command. When Auto starts, the chosen path command takes over the drivetrain;
when its `isFinished()` returns true, it ends and the default command comes
back. `Commands.sequence(...)` runs commands one after another, which is how
*There and back* chains two paths.

### Making a path

`RobotContainer.followPath` gives WPILib's `TrajectoryGenerator` a start pose,
some waypoints and an end pose. It fits a smooth curve through them and works
out where the robot should be at every moment without going faster than
`TrajectoryConfig` allows. The poses' rotations are the *direction of travel*
at the start and end, not which way the robot faces.

### Following it

`commands/FollowPath.java`: every loop, look up where the path says the robot
should be right now (`trajectory.sample(time)`), then:

1. **Feedforward:** drive at the path's speed in the path's direction. If the
   robot were perfect, this alone would follow the path.
2. **Feedback:** add a correction toward the path for however far off the
   robot is (a PID controller on x and one on y).
3. **Heading:** a third PID turns the robot to the heading you asked for,
   independent of the path's direction.

The command ends when the path's total time is up. The numbers live in
`Constants.Path`.

There are two control loops stacked here. `FollowPath` decides how the whole
robot should move; each `SwerveModule` then runs its own feedforward and PID
to make its wheel match. WPILib also has a ready-made `HolonomicDriveController`
that does the three steps above; this lesson writes them out so you can see
them.

## Things to try

Each of these has a `TRY IT:` comment at the line to change.

- Set `kTranslationP` to `0.0` (`Constants.java`). With feedforward alone,
  watch the ghost and the robot drift apart. Then try `6.0`.
- Raise the path's `kMaxSpeedMetersPerSecond` to `4.5` (`Constants.java`,
  `Path` section). The drivetrain tops out at 4.0, so the robot falls behind
  the ghost on the straight parts.
- Add your own path (`RobotContainer.java`): copy the "S-curve" option, move
  the waypoints, and give it a new name. It shows up in the Auto tab after
  **Restart**.
- Make the robot face the center of the field the whole way
  (`commands/FollowPath.java`; hint: the heading doesn't have to be a
  constant).
