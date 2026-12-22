# Swerve Drive with Commands v3 (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**After Swerve Drive (2027).** The same simulated swerve drivetrain, rewritten
with **Commands v3**, WPILib 2027's new command library. The robot drives
exactly as it did in the Swerve Drive lesson; only the way the commands are
written changes. Read the two projects side by side to see the difference. It
runs on **Java 25**.

> **Commands v3 is still changing.** It is new in WPILib 2027, and its API is
> still changing from one release to the next. This lesson is a first look,
> built on WPILib 2027 Beta 1. Pitstop's other 2027 lessons use **Commands
> v2**, the library teams know from 2026. We'll move lessons to Commands v3
> once its API settles.

## What you'll learn

- How a drivetrain becomes a Commands v3 **mechanism**, with a **default
  command** for joystick driving and a **periodic callback** for odometry,
  logging and the simulator.
- How to write a timed drive as ordinary code that runs over time, with a
  `while` loop and `coroutine.yield()`.
- How to build autos both ways: from pieces with `Command.sequence(...)`, and
  as a list of steps with `await(...)` and a `for` loop.
- How to start the auto from a **trigger** instead of `autonomousStart()`.

The swerve ideas themselves (kinematics, module states, field-relative
driving, odometry) are explained in the **Swerve Drive (2027)** lesson and in
the comments in `mechanisms/Drivetrain.java` and `SwerveModule.java`.

## v2 and v3 in one table

| Commands v2 (Swerve Drive 2027) | Commands v3 (this lesson) |
|------|------|
| `vendordeps/CommandsV2.json`, `org.wpilib.command2` | `vendordeps/CommandsV3.json`, `org.wpilib.command3` |
| `class Drivetrain extends SubsystemBase` | `class Drivetrain implements Mechanism` |
| `periodic()` and `simulationPeriodic()` | One periodic callback, `Scheduler.getDefault().addPeriodic(this::update)` |
| `run(() -> drive(...))` for the default command | `runRepeatedly(() -> drive(...))`, named, one priority step below the default |
| `run(...).withTimeout(s).andThen(runOnce(this::stop))` | `run(coroutine -> { while (...) { drive(...); coroutine.yield(); } stop(); })` |
| `Commands.runOnce(drivetrain::resetHeading)` | `Command.noRequirements(coroutine -> drivetrain.resetHeading())` |
| `Commands.none()` | `Command.noRequirements(coroutine -> {})` |
| `withName("...")` is optional | Every command gets a name: `.named("...")` |
| `Commands.sequence(...)` | `Command.sequence(...)`, or write the steps out with `await(...)` |
| `CommandScheduler.getInstance().run()` | `Scheduler.getDefault().run()` |
| Auto started in `autonomousStart()`, cancelled in `teleopStart()` | `RobotModeTriggers.autonomous().whileTrue(...)` |
| `asProxy()` so an auto can run twice | Not needed: a command can run again once it has finished |

The two libraries can't be in the same project: a robot uses one or the
other.

## How to read this project

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        runs the Scheduler every 20 ms; nothing else
     └─ RobotContainer.java   the drivetrain, the sticks and buttons, autos and the auto trigger
         └─ mechanisms/Drivetrain.java     the mechanism: drive commands, kinematics, odometry
             └─ mechanisms/SwerveModule.java   one wheel: drive and steer control loops (unchanged)
Constants.java       every number that describes the robot (unchanged)
```

1. **`mechanisms/Drivetrain.java`** first. Compare `driveCommand` and
   `driveFor` with the Swerve Drive lesson's, and see how `update()` takes
   over from `periodic()` and `simulationPeriodic()`.
2. **`RobotContainer.java`**: the buttons, the autos and the auto trigger.
   *Drive a square* is built with `Command.sequence`, the v2 way. *Drive a
   hexagon* is a `for` loop of `await(...)` steps, the v3 way.
3. **`Robot.java`**: smaller than before. The auto starts from a trigger.

Comments marked **`TRY IT:`** point at the experiments below.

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

Click the Driver Station first so it gets the keys.

AdvantageScope opens with the **Field** and **Swerve** tabs, as in the Swerve
Drive lesson.

## Autonomous

Pick a routine in the Driver Station's **Auto** tab, then enable **Auto**. Each
run starts from the same spot.

- **Drive forward 2 m**
- **Drive a square**: forward, left, back, right, without turning.
- **Drive a hexagon**: six 1 m legs, written as a `for` loop.
- **Spin while driving**: drives straight while spinning, which only swerve can
  do.

## How it works

### Commands that read top to bottom

A v2 command is split into pieces the scheduler calls: start, a step every
20 ms, and a check for whether it's done. A v3 command is one block of code.
When it calls `coroutine.yield()`, it pauses and the scheduler moves on; 20 ms
later the command carries on from the same line. That's what lets `driveFor`
be a plain `while` loop that drives until its timer runs out and then stops,
and an auto be a list of `await(...)` steps.

Behind the scenes v3 uses a Java feature called *continuations* to pause and
resume the code. You never touch them directly; `coroutine.yield()`,
`await(...)` and `wait(...)` are all you need.

### The mechanism, its default command and its periodic callback

The drivetrain's **default command** is the joystick driving. The scheduler
runs it whenever no other command is using the drivetrain. Its priority is one
step below the default, so an auto's `driveFor` takes over from it, and the
sticks come back when the auto ends.

A v3 mechanism has no `periodic()`, but odometry, logging and the simulator
still need to run every loop, in every mode. The drivetrain adds a **periodic
callback** for them with `Scheduler.getDefault().addPeriodic(this::update)`. A
periodic callback must not drive the robot; that's the commands' job. The one
exception is safety: when the robot is disabled, `update()` stops the wheels.

When the robot is disabled, the scheduler stops every command that uses a
mechanism, just as v2 did.

### The auto trigger

`RobotModeTriggers.autonomous().whileTrue(...)` runs a command while the robot
is enabled in Auto and cancels it when Auto ends. That command resets the pose
to the starting spot, then `await`s the routine picked in the Auto tab.

### Stopping however a command ends

`driveFor` in `Drivetrain.java` stops the wheels in `.whenExited(this::stop)`,
not after its loop. Code after the loop runs only when the time is up. A
command can also be cancelled partway, for example when Auto ends mid-drive,
and then the rest of its block never runs. `whenExited(...)` runs either way.

## Things to try

- Add a "Drive a triangle" auto in `configureAutos()` in `RobotContainer.java`:
  copy the hexagon and change `sides` to 3.
- Lower `kMaxSpeedMetersPerSecond` in `Constants.java` and see how driving
  changes.
- Change the steer PID's `8.0` in `SwerveModule.java` to `1.0` or `30.0` and
  watch the module arrows in AdvantageScope.
- Move a stick during an auto. Nothing happens: the auto's `driveFor` has the
  drivetrain, so the joystick command waits. Once the routine finishes, the
  joystick command takes over again, even before Auto ends. Press A instead:
  it doesn't need the drivetrain, so it runs alongside the auto and changes
  which way "forward" points.

## What's different from the 2026 version

Everything the **Swerve Drive (2027)** lesson lists under *What's different
from the 2026 version* applies here too: the `org.wpilib` packages,
`ChassisVelocities`, `SwerveModuleVelocity`, `Telemetry.log`, `Selectable`,
the field's new center origin and `driverForward()`, and the rest, marked in the code with **`Changed in 2027:`** comments. On top of
that, this lesson swaps 2026's command library for Commands v3, as the table
at the top shows. Changes that come from Commands v3 are marked **`Commands
v3:`**.

## Why this lesson doesn't use op modes

WPILib's own Commands v3 template also uses `OpModeRobot`, where you write each
Teleop and Auto routine as its own class and pick one in the Driver Station.
This lesson keeps `TimedRobot`, with its Teleop, Auto and Utility modes and an
auto picked in the Auto tab, so that the only thing that changes from the
Commands v2 lesson is the command library. To try op modes, make a project from
WPILib's Commands v3 template: when the robot program uses `OpModeRobot`,
Pitstop's Driver Station shows an **Op mode** list under the mode buttons.
