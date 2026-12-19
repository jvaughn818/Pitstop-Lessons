# Robot Starter (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

A minimal WPILib **2027** command-based robot for the new SystemCore
controller. It runs on **Java 25** and uses WPILib's built-in `Telemetry`
logging and `Selectable` autonomous chooser. This is your starting point for
writing 2027 robot code that runs in simulation.

> WPILib 2027 is in beta (this project uses `2027.1-1.0-beta`, Beta 1). APIs may
> still change before the season release.

## What you'll learn

- How a **command-based** robot project is laid out, and which file owns which
  job.
- How the robot code runs as a **loop**, 50 times a second, and how the
  **CommandScheduler** fits into it.
- How to send a value to **AdvantageScope** with `Telemetry.log(...)` and
  watch it change.
- How an **autonomous chooser** puts routines in the Driver Station's Auto tab.

## How to read this project

Every command-based robot has the same shape. This starter has only the top of
it; later lessons add subsystems and commands underneath `RobotContainer`.

```text
first/Main.java            starts WPILib, which creates Robot
 └─ robot/Robot.java        the lifecycle: runs the CommandScheduler every 20 ms, starts the auto
     └─ robot/RobotContainer.java   builds the robot: the auto chooser, a counter and a pose
         └─ robot/subsystems/...    (none yet) one file per mechanism: drivetrain, arm, intake
robot/Constants.java       (none yet) every number that describes the robot, in one place
```

Read the files in this order; each one has comments explaining how it works.

1. **`RobotContainer.java`** first. **Write your code here.** It builds the
   autonomous chooser, and its `robotPeriodic()` logs a counter and a pose
   that drives in a circle every loop.
2. **`Robot.java`**: runs the command scheduler, calls into `RobotContainer`,
   and starts and stops the chosen auto. You shouldn't need to edit it.
3. **`../Main.java`**: starts the robot. Leave it alone.

When your robot grows, add a `Constants.java` beside `Robot.java` for motor
IDs, speeds and gains, and one file per mechanism under `subsystems/`.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

Click **Start** in the Pitstop Driver Station to build and start the robot in
simulation (the first build takes a minute). Then choose a mode, such as
**Teleop**, and click **Enable**. Telemetry shows up in AdvantageScope and the
Driver Station panel as the robot runs.

The starter logs a counter that increments every loop and a robot pose that
drives in a circle, both through `Telemetry.log(...)`, so you can confirm that
edit → run → telemetry is working end to end. Edit `RobotContainer.java`,
click **Restart**, and watch your changes appear in AdvantageScope.

### Choosing an autonomous routine

`RobotContainer` publishes a `Selectable` chooser named **Auto choices**. Open
the Driver Station's **Auto** tab, pick a routine, then enable **Auto**: the
selected routine prints a message to the console.

## How it works

### Command-based in one paragraph

A **subsystem** is a piece of the robot with its own motors, like a drivetrain
or an arm. A **command** is an action that uses one or more subsystems ("drive
forward 2 m", "raise the arm"), or here, just prints a message
(`Commands.print(...)`). A **trigger** starts a command, usually a controller
button. Every 20 ms, `Robot.robotPeriodic()` runs the **CommandScheduler**,
which calls each subsystem's `periodic()`, starts commands whose triggers
fired, and runs one step of each running command. When Auto is enabled,
`Robot.autonomousStart()` asks `RobotContainer` for the chosen routine and
schedules it; `autonomousEnd()` cancels it when Auto ends.

### The loop

Robot code never "finishes". WPILib calls `robotPeriodic()` every 20 ms (50
times a second) for as long as the robot is on, in every mode. So each line in
it runs over and over: `counter++` adds one each loop, and the pose is worked
out again from the timer each loop. Anything that has to be remembered between
loops, like `counter`, is a **field** of the class rather than a local
variable.

### Logging

`Telemetry.log("Counter", counter)` publishes a value under a name (its
**key**), under `/Telemetry/` in NetworkTables, which is how AdvantageScope
sees it live. Find `Counter` and `RobotPose` in AdvantageScope's list of values
and drag them onto a graph or the field view. If it's logged, you can graph it.

## Things to try

Each of these has a `TRY IT:` comment at the line to change, all in
`RobotContainer.java`. Click **Restart** after each edit.

- Change `radius` from `2.0` to `1.0`. The circle on the field gets smaller.
- Change `omega` to `2.0`. The robot goes round twice as fast.
- Count by 10 instead of 1: replace `counter++` with `counter += 10;` and
  watch the `Counter` graph climb ten times as steeply.
- Log a new value: add `Telemetry.log("Seconds", seconds);` after the
  `double seconds` line, then find **Seconds** in AdvantageScope.
- Add a third auto: `autoChooser.add("Count down", Commands.print("3, 2, 1!"));`
  before `Tunables.publish(...)`, then pick it in the Auto tab.

## What's different from the 2026 version

Every change is marked in the code with a **`Changed in 2027:`** comment.
Search for it to see them all side by side with what 2026 used.

| 2026 | 2027 |
|------|------|
| `frc.robot` package | `first.robot` (and `first.Main`) |
| `edu.wpi.first.wpilibj.RobotBase`, `Timer` | `org.wpilib.framework.RobotBase`, `org.wpilib.system.Timer` |
| `edu.wpi.first.math.geometry` | `org.wpilib.math.geometry` |
| `edu.wpi.first.wpilibj2.command` (WPILibNewCommands) | `org.wpilib.command2`, a vendor library (`vendordeps/CommandsV2.json`) |
| AdvantageKit's `LoggedRobot`, with `Logger` setup and `Constants.java` picking the mode | WPILib's `TimedRobot`; no logging setup and no `Constants.java` |
| `Logger.recordOutput("Counter", value)` | `Telemetry.log("Counter", value)`, under `/Telemetry/` |
| `SendableChooser` + `SmartDashboard.putData` | `Selectable` + `Tunables.publish`; `addDefault` / `add` (were `setDefaultOption` / `addOption`) |
| Scheduler run at the top of `RobotContainer.robotPeriodic()` | Scheduler run in `Robot.robotPeriodic()` |
| Test mode, `testInit()` | Utility mode, `utilityStart()` / `utilityPeriodic()` |

The 2026 starter has no auto chooser; this one adds it. The ideas (the loop,
subsystems, commands, logging) are exactly the same.
