# Robot Starter

> Owner: **Pitstop** · Author: **jvaughn818**

A minimal WPILib command-based robot wired up with [AdvantageKit](https://docs.advantagekit.org)
logging. This is your starting point for writing robot code that runs in
simulation.

## What you'll learn

- How a **command-based** robot project is laid out, and which file owns which
  job.
- How the robot code runs as a **loop**, 50 times a second.
- How to send a value to **AdvantageScope** with `Logger.recordOutput(...)` and
  watch it change.
- The edit → run → telemetry cycle you'll use in every other lesson.

## How to read this project

Every command-based robot has the same shape. This starter has only the top of
it; later lessons add subsystems and commands underneath `RobotContainer`.

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        the lifecycle: sets up logging, then calls RobotContainer every 20 ms
     └─ RobotContainer.java   builds the robot; in this starter, logs a counter and a pose
         └─ subsystems/...    (none yet) one file per mechanism: drivetrain, arm, intake
Constants.java       settings and numbers in one place; here, AdvantageKit's run mode
```

Read the files in this order; each one has comments explaining how it works.

1. **`RobotContainer.java`** first. **Write your code here.** Its
   `robotPeriodic()` runs every loop: it runs the command scheduler, then logs
   a counter and a pose that drives in a circle.
2. **`Robot.java`**: sets up AdvantageKit logging and calls
   `RobotContainer.robotPeriodic()`. You shouldn't need to edit it.
3. **`Constants.java`**: selects the AdvantageKit runtime mode (sim vs.
   replay). Later, your robot's numbers go here too.
4. **`Main.java`**: the same in every project. You never edit it.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

Click **Start** in the Pitstop Driver Station to build and start the robot in
simulation (the first build takes a minute). Then choose a mode, such as
**Teleop**, and click **Enable**. Telemetry shows up in AdvantageScope and the
Driver Station panel as the robot runs.

The starter logs a counter that increments every loop and a robot pose that
drives in a circle, both through AdvantageKit's `Logger.recordOutput(...)`, so
you can confirm that edit → run → telemetry is working end to end. Edit
`RobotContainer.java`, click **Restart**, and watch your changes appear in
AdvantageScope.

## How it works

### Command-based in one paragraph

A **subsystem** is a piece of the robot with its own motors, like a drivetrain
or an arm. A **command** is an action that uses one or more subsystems ("drive
forward 2 m", "raise the arm"). A **trigger** starts a command, usually a
controller button. Every 20 ms, `CommandScheduler.getInstance().run()` calls
each subsystem's `periodic()`, starts commands whose triggers fired, and runs
one step of each running command. This starter has no subsystems or commands
yet, but it already runs the scheduler in `RobotContainer.robotPeriodic()`, so
anything you add starts working straight away. `RobotContainer` is where you'll
create the subsystems and connect buttons to commands.

### The loop

Robot code never "finishes". WPILib calls `robotPeriodic()` every 20 ms (50
times a second) for as long as the robot is on, in every mode. So each line in
it runs over and over: `counter++` adds one each loop, and the pose is worked
out again from the timer each loop. Anything that has to be remembered between
loops, like `counter`, is a **field** of the class rather than a local
variable.

### Logging

`Logger.recordOutput("Counter", counter)` publishes a value under a name (its
**key**). `Robot.java` points AdvantageKit's logger at NetworkTables, which is
how AdvantageScope sees the values live. Find `Counter` and `RobotPose` in
AdvantageScope's list of values and drag them onto a graph or the field view.
Log anything you want to see: if it's logged, you can graph it.

## Things to try

Each of these has a `TRY IT:` comment at the line to change, all in
`RobotContainer.java`. Click **Restart** after each edit.

- Change `radius` from `2.0` to `1.0`. The circle on the field gets smaller.
- Change `omega` to `2.0`. The robot goes round twice as fast.
- Count by 10 instead of 1: replace `counter++` with `counter += 10;` and
  watch the `Counter` graph climb ten times as steeply.
- Log a new value: add `Logger.recordOutput("Seconds", seconds);` after the
  `double seconds` line, then find **Seconds** in AdvantageScope.
