# Logging and Replay with AdvantageKit (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**After Mechanisms (2027).** The same elevator and arm, the same buttons and
the same positions, rewritten with **AdvantageKit**, the logging framework
many FRC teams use. AdvantageKit records everything the robot code reads
(sensors, the Driver Station, the auto picked) to a log file. Later you can
**replay** that log: run your code again, feeding it the recorded inputs, and
log what it does now. You can change the code between the two and see what
the new code would have done in that same match.

It runs on **Java 25** and WPILib 2027 Beta 1 (`2027.1-1.0-beta`) with
AdvantageKit `27.0.0-beta-1`. Both are in beta, so their APIs may change before
the season release.

## What you'll learn

- How AdvantageKit's **IO layer** splits a subsystem into its logic and its
  hardware (`ElevatorIO`, `ElevatorIOSim`), and why that makes replay possible.
- How **`@AutoLog`** inputs, `Logger.processInputs` and `Logger.recordOutput`
  decide what goes in the log.
- How to record a log in simulation, **replay** it with `./gradlew replay`,
  and open both in AdvantageScope with **File → Open Log**.
- The one rule replay depends on: the logic may only read logged inputs.

## How to read this project

Every command-based robot has the same shape. Read the files in this order;
each one has comments explaining how it works. If you've done Mechanisms
(2027), the subsystems, the IO files and `Robot.java` are what changed.

```text
first/Main.java      starts WPILib, which creates Robot
 └─ Robot.java        LoggedRobot: sets up the logger for real, sim or replay
     └─ RobotContainer.java   builds the robot: picks each subsystem's IO, buttons, autos
         ├─ subsystems/ElevatorIO.java      the elevator's inputs (@AutoLog) and outputs
         ├─ subsystems/ElevatorIOSim.java   ...implemented by the physics simulator
         ├─ subsystems/Elevator.java        the logic: inputs in, decide, outputs out
         ├─ subsystems/ArmIO.java, ArmIOSim.java, Arm.java   the same for the arm
         └─ MechanismView.java              draws the robot, logged as an output (read last)
Constants.java       the robot, and which Mode (REAL, SIM, REPLAY) this run is in
build.gradle         the @AutoLog annotation processor and the replay task
vendordeps/          AdvantageKit.json: the AdvantageKit library
```

1. **`subsystems/ElevatorIO.java`**: what the elevator's hardware can tell the
   code (`ElevatorIOInputs`) and what the code can tell it (`setVoltage`).
2. **`subsystems/ElevatorIOSim.java`**: the simulator behind that interface.
   A real robot has another class here that talks to a motor controller.
3. **`subsystems/Elevator.java`**: the three steps every loop: inputs in, logic,
   outputs out.
4. **`Robot.java`**: where the log goes in each mode.
5. **`RobotContainer.java`**: which IO each subsystem gets, and the auto
   chooser (a `Selectable` published with `Tunables.publish`).
6. **`subsystems/Arm*.java`** follow the elevator's pattern exactly.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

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

AdvantageScope's **Mechanism**, **Elevator** and **Arm** tabs work just as in
Mechanisms, but every value now comes through AdvantageKit. Look in
AdvantageScope's sidebar under `AdvantageKit`: the inputs are under
`Elevator` and `Arm`, and everything the code decided is under `RealOutputs`.

While it runs, AdvantageKit also writes the whole run to a file in the
project's `logs/` folder, a new one each time you click Start, named
`akit_<date>_<time>.wpilog`.

## Replaying a log

1. Click **Start**, drive the robot through a few positions (or run an
   auto), then click **Stop**. That log is now in `logs/`.
2. Open the editor's terminal (**Terminal → New Terminal**) and run:

   ```bash
   ./gradlew replay
   ```

   It replays the newest log in `logs/` (or pick one with
   `./gradlew replay -Plog=logs/<name>.wpilog`) as fast as it can and writes
   a copy ending in `_sim.wpilog` next to it. It takes a few seconds.
3. In AdvantageScope, choose **File → Open Log** and pick the `_sim.wpilog`
   file. The **Replay** tab graphs each mechanism's volts twice: what the code
   decided in the run (`RealOutputs`) and what it decided in replay
   (`ReplayOutputs`). With the code unchanged, the lines lie exactly on top of
   each other.
4. Choose **File → Connect Live** to go back to the running robot.

Replay runs without Pitstop's Driver Station connection, which is why it's a
terminal command and not the Start button: AdvantageKit refuses to replay
while any simulator extension is loaded.

## How it works

### Command-based in one paragraph

A **subsystem** is a piece of the robot with its own hardware (`Elevator`,
`Arm`). A **command** is an action that uses one or more subsystems
(`elevator.moveTo(0.7)`). A **trigger** starts a command, here a button:
`driver.y().onTrue(high())`. Every 20 ms, `Robot.robotPeriodic()` runs the
**CommandScheduler**, which calls each subsystem's `periodic()`, starts
commands whose triggers fired, and runs one step of each running command.

### Inputs, logic, outputs

Each subsystem's `periodic()` does three things, in this order:

1. **Inputs in.** `io.updateInputs(inputs)` reads the hardware, and
   `Logger.processInputs("Elevator", inputs)` writes every field to the log
   under `/Elevator/`. In replay, `io` is an empty `new ElevatorIO() {}`, and
   `processInputs` goes the other way: it fills `inputs` from the log.
2. **Logic.** The motion profile, feedforward and PID decide a voltage, from
   `inputs` only.
3. **Outputs out.** `io.setVoltage(volts)` drives the motor, and
   `Logger.recordOutput("Elevator/Volts", volts)` logs the decision under
   `/RealOutputs/` (or `/ReplayOutputs/` in replay).

`@AutoLog` on `ElevatorIOInputs` makes AdvantageKit generate
`ElevatorIOInputsAutoLogged` when the code compiles: the class that knows how
to write those fields and read them back. You never edit it; it's in
`build/generated/`.

### The rule replay depends on

Replay only works if the logic reads nothing the log doesn't have. Read
sensors through the IO's inputs. Read the Driver Station normally
(`RobotState.isDisabled()`); AdvantageKit logs it for you. Pick autos with a
`Selectable` published with `Tunables.publish`: AdvantageKit logs every
published tunable, so replay knows which auto ran. Reading a motor controller
directly from `Elevator.java` would work in simulation but give replay
different numbers.

### Modes

`Constants.currentMode()` says which of three modes a run is in:

| Mode | When | IO | Log goes to |
|------|------|----|-------------|
| `REAL` | on a robot | hardware IO classes | the robot's log folder, and live |
| `SIM` | **Start** in Pitstop | `ElevatorIOSim`, `ArmIOSim` | `logs/`, and live |
| `REPLAY` | `./gradlew replay` | empty IO | `logs/<name>_sim.wpilog` |

This robot has no hardware IO classes yet, so `REAL` uses the empty ones too.
A real robot adds, say, an `ElevatorIOTalonFX` and picks it in
`RobotContainer` for `REAL`; the Motor Controllers lesson shows how a TalonFX
is set up.

## Things to try

Each of these has a `TRY IT:` comment at the line to change, or is a step in
the terminal.

- Record a run, then replay it. Open the `_sim.wpilog`: on the **Replay** tab,
  `RealOutputs` and `ReplayOutputs` match exactly.
- Double the arm's `kP` (`Constants.Arm`) and replay the **same** log again
  with `./gradlew replay -Plog=logs/<the original>.wpilog`. The arm's angle
  comes from the log, so it doesn't change, but `ReplayOutputs/Arm/Volts`
  does: replay shows what the new gains would have asked for.
- Log something new: add `Logger.recordOutput("Elevator/AtGoal", atGoal());`
  to `Elevator.periodic()`, then replay an old log. The new value appears in
  the `_sim` log even though the original run never logged it.
- Add a fifth position on the right bumper (U key) in `RobotContainer.java`:
  `driver.rightBumper()`.

## What's different from the 2026 version

The AdvantageKit ideas and API (IO layers, `@AutoLog`, `processInputs`,
`recordOutput`, replay) are the same as in **Logging and Replay with
AdvantageKit (2026)**. What changed is mostly WPILib around them, plus
AdvantageKit's auto chooser; each change is marked in the code with a
**`Changed in 2027:`** comment:

| 2026 | 2027 |
|------|------|
| `frc.robot` package | `first.robot` (and `first.Main`) |
| `edu.wpi.first.wpilibj...` imports | `org.wpilib...` (`org.wpilib.framework`, `org.wpilib.math`, ...) |
| `edu.wpi.first.wpilibj2.command` | `org.wpilib.command2` |
| `LoggedDashboardChooser` (`addOption`, `addDefaultOption`, `get`) | WPILib's `Selectable` + `Tunables.publish` (`addDefault`, `add`, `getSelected`); AdvantageKit logs it for replay |
| `DriverStation.isDisabled()` | `RobotState.isDisabled()` |
| `sim.getPositionMeters()`, `getAngleRads()`, `getCurrentDrawAmps()` | `getPosition()`, `getAngle()`, `getMotorCurrent()` |
| `MathUtil.clamp` | Java's `Math.clamp` |
| `edu.wpi.first.math.util.Units` | `org.wpilib.math.util.UnitConversions` |
| `DCMotor.KtNMPerAmp`, `rOhms`, `KvRadPerSecPerVolt` | `Kt`, `R`, `Kv` |
| `autonomousInit()`, `teleopInit()` | `autonomousStart()`, `teleopStart()` |
| Test mode, `testInit()` | Utility mode, `utilityStart()` |
| `annotationProcessor "...:akit-autolog:..."` in `build.gradle` | `akit-processor` |
| `new WPILOGWriter("logs")` writes `.wpilog` | it writes XZ-compressed `.wpilogxz`; simulation adds `.withNoCompression()` so a log cut short by Stop still opens |
| `./gradlew replay` runs the robot JAR | it runs the robot's classpath, with the same Java 25 flags as Start |
