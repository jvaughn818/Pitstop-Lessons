# Commands v3: Elevator and Arm (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**After Mechanisms (2027).** The same elevator and arm, rewritten with
**Commands v3**, WPILib 2027's new command library. The robot does exactly
what it did in the Mechanisms lesson; only the way the commands are written
changes. Read the two projects side by side to see the difference.

> **Commands v3 is still changing.** It is new in WPILib 2027, and its API is
> still changing from one release to the next. This lesson is a first look,
> built on WPILib 2027 Beta 1. Pitstop's other 2027 lessons use **Commands
> v2**, the library teams know from 2026. We'll move lessons to Commands v3
> once its API settles.

## What you'll learn

- What Commands v3 is, and how it differs from the Commands v2 you already
  know.
- How to write a command as ordinary code that runs over time, with
  `coroutine.yield()`, `await(...)` and `wait(...)`.
- How **mechanisms**, **default commands** and **periodic callbacks** replace
  subsystems and their `periodic()` method.
- How to start the auto from a **trigger** instead of `autonomousStart()`.

## v2 and v3 in one table

| Commands v2 (2026, and the other 2027 lessons) | Commands v3 (this lesson) |
|------|------|
| `vendordeps/CommandsV2.json`, `org.wpilib.command2` | `vendordeps/CommandsV3.json`, `org.wpilib.command3` |
| `class Elevator extends SubsystemBase` | `class Elevator implements Mechanism` |
| `periodic()` runs every loop | No `periodic()`: commands steer, and `Scheduler.getDefault().addPeriodic(...)` handles logging and simulation |
| `runOnce(...).andThen(waitUntil(...))` | `run(coroutine -> { ... coroutine.yield(); ... })`: a loop that pauses each 20 ms |
| `withName("...")` is optional | Every command gets a name: `.named("...")` |
| `Commands.sequence(...)`, `Commands.parallel(...)` | `Command.sequence(...)`, `Command.parallel(...)`, or write the steps out with `await(...)` |
| `Commands.waitSeconds(1.0)` | `Command.waitFor(Seconds.of(1.0))`, or `coroutine.wait(Seconds.of(1.0))` inside a command |
| `CommandScheduler.getInstance().run()` | `Scheduler.getDefault().run()` |
| Auto started in `autonomousStart()`, cancelled in `teleopStart()` | `RobotModeTriggers.autonomous().whileTrue(...)` |
| `asProxy()` so an auto can run twice | Not needed: a command can run again once it has finished |

The two libraries can't be in the same project: a robot uses one or the
other.

## How to read this project

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        runs the Scheduler every 20 ms; nothing else
     └─ RobotContainer.java   mechanisms, buttons, autos and the auto trigger
         ├─ mechanisms/Elevator.java   commands written as loops, a default command, a periodic callback
         ├─ mechanisms/Arm.java        the same pattern, plus gravity that depends on angle
         └─ MechanismView.java         draws the robot for AdvantageScope (unchanged)
Constants.java       every number that describes the robot (unchanged)
```

1. **`mechanisms/Elevator.java`** first. Compare `moveTo` with the Mechanisms
   lesson's: the v3 version is a loop that steers, then yields until the next
   loop, until the carriage arrives.
2. **`RobotContainer.java`**: the two autos show both ways to combine
   commands. *Score high, then stow* is built from pieces with
   `Command.sequence`, the v2 way. *Visit every position* is written as a list
   of steps with `await` and `wait`, the v3 way.
3. **`Robot.java`**: smaller than before. The auto starts from a trigger.

## Running it

1. Click **Start**. The first build takes a minute.
2. Choose **Teleop** and click **Enable**, then press:

| Position | Gamepad | Keyboard | Elevator | Arm |
|----------|---------|----------|----------|-----|
| Stow | A | K | 0 m | -60° |
| Low | B | L | 0.3 m | 0° |
| Mid | X | J | 0.7 m | 30° |
| High | Y | I | 1.15 m | 60° |

Click the Driver Station first so it gets the keys. Or pick an auto in the
**Auto** tab and enable **Auto**.

AdvantageScope opens on the **Mechanism** tab, as in the Mechanisms lesson.
The **Elevator** and **Arm** tabs graph the actual position (green) against
the profile's setpoint (blue) and the goal (orange).

## How it works

### Commands that read top to bottom

A v2 command is split into pieces the scheduler calls: start, a step every
20 ms, and a check for whether it's done. A v3 command is one block of code.
When it calls `coroutine.yield()`, it pauses and the scheduler moves on; 20 ms
later the command carries on from the same line. That's what lets the
elevator's `moveTo` be a plain `do ... while` loop, and an auto be a list of
`await(...)` steps.

Behind the scenes v3 uses a Java feature called *continuations* to pause and
resume the code. You never touch them directly; `coroutine.yield()`,
`await(...)` and `wait(...)` are all you need.

### Mechanisms and default commands

A v3 mechanism has no `periodic()`, so nothing steers the elevator unless a
command is running. When `moveTo` finishes, the scheduler starts the
elevator's **default command**, `hold()`, which keeps steering toward the last
goal so the carriage doesn't fall. Its priority is just below the default, so
any button press takes over from it.

Logging and the simulator still need to run every loop, in every mode. Each
mechanism adds a **periodic callback** for them with
`Scheduler.getDefault().addPeriodic(this::update)`. A periodic callback must
not move the mechanism; that's the commands' job.

When the robot is disabled, the scheduler stops every command that uses a
mechanism, just as v2 did.

## Things to try

- Add a fifth position on the right bumper (U key) in `RobotContainer.java`:
  `driver.rightBumper()`.
- Add an auto that goes high and back to stow three times, using a `for` loop
  inside `Command.noRequirements(coroutine -> { ... })`.
- Press a button during an auto. The button's command needs the elevator and
  the arm, so the scheduler cancels the whole auto, not just its current step,
  as v2 does with a sequence.

## What's different from the 2026 version

Everything the **Mechanisms (2027)** lesson lists under *What's different from
the 2026 version* applies here too: the `org.wpilib` packages, `Telemetry.log`,
`Selectable`, `RobotState` and the rest, marked in the code with
**`Changed in 2027:`** comments. On top of that, this lesson swaps 2026's
command library for Commands v3, as the table at the top shows. Changes that
come from Commands v3 are marked **`Commands v3:`**.

## Why this lesson doesn't use op modes

WPILib's own Commands v3 template also uses `OpModeRobot`, where you write each
Teleop and Auto routine as its own class and pick one in the Driver Station.
This lesson keeps `TimedRobot`, with its Teleop, Auto and Utility modes and an
auto picked in the Auto tab, so that the only thing that changes from the
Commands v2 lesson is the command library. To try op modes, make a project from
WPILib's Commands v3 template: when the robot program uses `OpModeRobot`,
Pitstop's Driver Station shows an **Op mode** list under the mode buttons.
