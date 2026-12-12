# Debugging (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**After lesson 3.** The elevator and arm from the Mechanisms lesson, but
someone has been changing the code and three things are broken. You'll find
each one with a different tool: the console's stack trace, breakpoints, and a
conditional breakpoint. These are the tools you'll reach for when a real robot
misbehaves. It runs on **Java 25** and WPILib 2027 (still in alpha).

Every bug is one or two lines. Try to find each one with the tool it
suggests before reading the answers at the bottom.

## What you'll learn

- How to read a **stack trace** to find the line where the robot code crashed.
- How to pause the robot with a **breakpoint** and read its variables and
  **call stack**.
- How to use **conditional breakpoints** and **logpoints** on code that runs
  every 20 ms.
- How to check a hunch against **AdvantageScope**'s graphs before reaching for
  the debugger.

## How to read this project

This is the Mechanisms robot, so it has the same command-based shape. The bugs
can be in any of these files.

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        the lifecycle: runs the CommandScheduler every 20 ms
     └─ RobotContainer.java   builds the robot: subsystems, buttons, autos
         ├─ subsystems/Elevator.java   a mechanism: owns its motor, hands out commands
         ├─ subsystems/Arm.java        the same pattern, plus gravity that depends on angle
         └─ MechanismView.java         draws the robot for AdvantageScope (read last)
Constants.java       every number that describes the robot, plus the button positions
```

1. **`RobotContainer.java`** first: the subsystems, the buttons and the autos.
2. **`subsystems/Elevator.java`**: commands only set a goal; `periodic()`
   steers toward it every 20 ms.
3. **`subsystems/Arm.java`**: the same pattern, with gravity that depends on
   the angle.
4. **`Constants.java`**: the robot's numbers, including the positions the
   buttons go to.
5. **`Robot.java`** and **`Main.java`**: the same in almost every project.

If you haven't done the Mechanisms lesson, its README explains the control
loop. Comments marked **`TRY IT:`** point at the experiments in *Things to
try*. Search for `TRY IT` to find them all.

## Running it

1. Click **Start**. The first build takes a minute.
2. Choose **Teleop** and click **Enable**, then press:

| Position | Gamepad | Keyboard | Elevator | Arm |
|----------|---------|----------|----------|-----|
| Stow | A | K | 0 m | -60° |
| Low | B | L | 0.3 m | 0° |
| Mid | X | J | 0.7 m | 30° |
| High | Y | I | 1.15 m | 60° |

Click the Driver Station first so it gets the keys.

AdvantageScope opens on the **Mechanism** tab. The **Elevator** and **Arm**
tabs graph the actual position (green), the profile's setpoint (blue) and the
goal (orange). The **Elevator** tab also graphs the motor voltage (pink,
right-hand axis).

## How it works

### Command-based in one paragraph

A **subsystem** is a piece of the robot with its own motors (`Elevator`,
`Arm`). A **command** is an action that uses one or more subsystems
(`elevator.moveTo(0.7)`). A **trigger** starts a command, here a button:
`driver.y().onTrue(high())`. Every 20 ms, `Robot.robotPeriodic()` runs the
**CommandScheduler**, which calls each subsystem's `periodic()`, starts
commands whose triggers fired, and runs one step of each running command.
That loop is why a breakpoint in `periodic()` pauses so often, and why
methods like `moveTo` run once at startup to *build* commands, long before a
button is pressed.

### The debugger in Pitstop

Click the **▾** beside **Start** and choose **Debug**. The robot waits until
the editor's debugger connects, which can take a little while the first time
the editor opens a project. Then it runs as normal until it reaches a
**breakpoint**. If a Debug run is already going, **Restart** runs it in
Debug again.

- **Set a breakpoint:** click in the editor's margin, just left of a line
  number. A red dot appears. The robot pauses *before* running that line.
- **While paused:** the **Run and Debug** view (the bug icon on the left)
  shows **Variables** (every local variable and field, with its value) and the
  **Call Stack** (which method called this one, and which called that).
- **Carry on:** the toolbar at the top of the editor has **Continue** (F5),
  **Step Over** (F10: run this line, stop at the next), **Step Into** (F11:
  follow a method call) and **Step Out** (Shift+F11).
- **Stop the robot** with Pitstop's **Stop** button, or the red stop button
  on the debug toolbar: either one ends the simulation.

While the robot is paused, everything is frozen: the motors keep their last
voltage and the Driver Station may say the robot code isn't responding. That's
expected. Click **Continue** and it picks up again.

## Bug 1: Auto crashes the robot

**Symptom:** pick **Visit every position** in the Driver Station's **Auto**
tab and enable **Auto**. The robot code stops, and the Console's **Code**
badge says **Robot crashed**.

**Tool: the stack trace.** Open the **Console** tab of the Driver Station, at the
bottom of the page. When Java
code throws an exception nobody catches, WPILib prints it with a **stack
trace**: the exception, a message, then one `at ...` line per method that was
running, innermost first. Read it top down:

1. The first line says *what* went wrong. Java's `NullPointerException`
   message even says which value was `null`.
2. The first `at frc.robot...` line is the line in *your* code where it
   happened. The lines below it are who called that.

You can see what's wrong from the stack trace. To check that you're right,
set a breakpoint on that line, choose **Debug** from the **▾** beside
**Start**, pick the same auto and enable
it. When it pauses, look at `name` and open `autos` in **Variables**.

## Bug 2: High doesn't raise the arm

**Symptom:** press **High** (Y, or I on the keyboard). The elevator goes up,
but the arm stays level instead of pointing up at 60°.

**Tool: breakpoints and the call stack.** Open `subsystems/Arm.java` and set a
breakpoint on the first line of `moveTo`, the `double goal = ...` line.
Choose **Debug** from the **▾** beside **Start**.

It pauses while the robot is still starting up, before you press anything.
That's a clue in itself: `moveTo` doesn't move the arm. It *builds* a command
that will move the arm later, and `RobotContainer` builds one for each button
when the robot starts.

Each time it pauses, look at `degrees` in **Variables**, and at the **Call
Stack** to see which position asked for it (`stow`, `low`, `mid` or `high`).
Press **Continue** to go to the next one. When a value looks wrong, click the
method below `moveTo` in the call stack: the editor jumps to the caller and
**Variables** shows *its* variables. Keep going up until you find where the
wrong number comes from.

Remove the breakpoint (click the red dot) when you're done, or it pauses ten
times every time the robot starts.

## Bug 3: Stow takes forever

**Symptom:** press **High**, wait for it, then press **Stow** (A, or K). The
arm swings down, but the elevator crawls, about a centimeter a second.

**Tool: AdvantageScope first, then a conditional breakpoint.** Open the
**Elevator** tab. Watch the pink voltage line while the elevator goes up, and
then while it's supposed to come down. What does the motor do on the way down?

Now find out why. `Elevator.periodic()` runs every 20 ms, so a plain
breakpoint there pauses 50 times a second, even when nothing is wrong. Use a
**conditional breakpoint** instead: right-click the margin beside the
`volts = Math.clamp(...)` line, choose **Add Conditional Breakpoint...**,
and type:

```java
setpoint.velocity < 0
```

Press Enter. Now it only pauses when the profile wants the elevator to go
*down*. Choose **Debug** from the **▾** beside **Start**, press **High**, then **Stow**. When it pauses, look at
`feedforward` and `feedback` in **Variables**: they add up to the voltage the
controller is asking for. Press **Step Over**, then open `this` in
**Variables** and look at `volts`: it's a field of the elevator, not a local
variable, so it isn't under **Local**.

**Logpoints** are the same idea without pausing. Right-click the margin,
choose **Add Logpoint...**, and type a message with values in braces, such as
`ff={feedforward} fb={feedback}`. Each time the line runs, the message goes to
the **Debug Console**. It's `System.out.println` without changing the code or
restarting the robot.

## Things to try

Each of these has a `TRY IT:` comment at the line it uses.

- Put a breakpoint on the first line of `RobotContainer`'s constructor, then
  use **Step Into** to follow how the robot builds itself at startup
  (`RobotContainer.java`).
- The debugger's **Watch** panel shows an expression every time it pauses. Add
  `Math.toDegrees(getAngleRadians())` while paused in the arm
  (`subsystems/Arm.java`, `periodic()`).
- After fixing bug 3, put a conditional breakpoint `volts == 12.0` on the
  `Telemetry.log("Elevator/Height", height)` line, and find out when the
  elevator runs flat out (`subsystems/Elevator.java`).

## What's different from the 2026 version

Every change is marked in the code with a **`Changed in 2027:`** comment.
Search for it to see them all side by side with what 2026 used.

| 2026 | 2027 |
|------|------|
| `frc.robot` package | `first.robot` (and `first.Main`) |
| `edu.wpi.first.wpilibj...` imports | `org.wpilib...` (`org.wpilib.framework`, `org.wpilib.math`, ...) |
| `edu.wpi.first.wpilibj2.command` | `org.wpilib.command2` |
| `DriverStation.isDisabled()` | `RobotState.isDisabled()` |
| NetworkTables `DoublePublisher` fields | `Telemetry.log("Elevator/Height", value)`, under `/Telemetry/` |
| `SmartDashboard.putData(mechanism)` | `Telemetry.log("Mechanism", mechanism)` every loop |
| `SendableChooser<String>` + `SmartDashboard.putData` | `Selectable<String>` + `Tunables.publish`; `addDefault` / `add` |
| `MathUtil.clamp` | Java's `Math.clamp` |
| `sim.getPositionMeters()`, `getAngleRads()` | `sim.getPosition()`, `getAngle()` |
| `DCMotor.KtNMPerAmp`, `rOhms`, `KvRadPerSecPerVolt` | `DCMotor.Kt`, `R`, `Kv` |
| `TimedRobot.kDefaultPeriod` | `TimedRobot.DEFAULT_PERIOD` |
| Test mode, `testInit()` | Utility mode, `utilityInit()` |

The ideas (subsystems, commands, the debugger) are exactly the same.

## Answers

The answers are in `ANSWERS.md`. Only open it once you've found the line, or
you're really stuck.
