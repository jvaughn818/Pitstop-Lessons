# Mechanisms: Elevator and Arm (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**Lesson 3.** A simulated elevator with an arm on its carriage. You'll see how
a mechanism moves to a position smoothly and holds it against gravity, using a
**motion profile**, **feedforward** and **PID**: the same recipe teams use for
lifts, arms, wrists and shooters. It runs on **Java 25** and WPILib 2027
(still in alpha).

## What you'll learn

- How a **command-based** robot is put together: subsystems, commands and
  triggers, and which file owns which job.
- How a mechanism reaches a position with a **motion profile**, holds it with
  **feedforward**, and corrects itself with **PID**.
- How to read live data in **AdvantageScope** to see what your code is doing.

## How to read this project

Every command-based robot has the same shape. Read the files in this order;
each one has comments explaining how it works.

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        the lifecycle: runs the CommandScheduler every 20 ms
     └─ RobotContainer.java   builds the robot: subsystems, buttons, autos
         ├─ subsystems/Elevator.java   a mechanism: owns its motor, hands out commands
         ├─ subsystems/Arm.java        the same pattern, plus gravity that depends on angle
         └─ MechanismView.java         draws the robot for AdvantageScope (read last)
Constants.java       every number that describes the robot, in one place
```

1. **`RobotContainer.java`** first. It shows the whole robot: which
   subsystems exist, which button starts which command, and the autos.
2. **`subsystems/Elevator.java`**: how one mechanism works. Commands only set
   a goal; `periodic()` steers toward it every 20 ms.
3. **`subsystems/Arm.java`**: compare it with the elevator. Only the gravity
   term changes.
4. **`Constants.java`**: the gains and limits you'll change in *Things to
   try*.
5. **`Robot.java`** and **`Main.java`**: the same in almost every project. You
   rarely edit them.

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

AdvantageScope opens on the **Mechanism** tab: a side view of the elevator
(orange) and the arm (blue). The **Elevator** and **Arm** tabs graph the actual
position (green) against the profile's setpoint (blue) and the goal (orange).

Disable the robot and watch the arm sag: with the motors off, gravity wins.

## How it works

### Command-based in one paragraph

A **subsystem** is a piece of the robot with its own motors (`Elevator`,
`Arm`). A **command** is an action that uses one or more subsystems
(`elevator.moveTo(0.7)`). A **trigger** starts a command, here a button:
`driver.y().onTrue(high())`. Every 20 ms, `Robot.robotPeriodic()` runs the
**CommandScheduler**, which calls each subsystem's `periodic()`, starts
commands whose triggers fired, and runs one step of each running command. A
subsystem runs one command at a time, so pressing a new button interrupts the
old move. `Commands.parallel(...)` runs commands together;
`Commands.sequence(...)` runs them one after another.

### The control loop

Each subsystem runs the same loop every 20 ms in `periodic()`:

1. **Motion profile:** `ProfiledPIDController` plans a smooth move to the goal
   (speed up, cruise, slow down) within `kMaxVelocity...` and
   `kMaxAcceleration...`. The *setpoint* is where that plan says to be right
   now.
2. **Feedforward:** the voltage the plan needs if the model were perfect:
   - Elevator: `kG + kV × speed`. `kG` holds the carriage up.
   - Arm: `kG × cos(angle) + kV × speed`. Gravity pulls an arm hardest when
     it is level and not at all when it points straight up.
3. **Feedback:** `kP × (setpoint − actual)` fixes whatever the feedforward gets
   wrong.

The gains in `Constants.java` are worked out from the motor model, so they
match the simulator. On a real robot you measure them with **SysId**.

WPILib also has `ElevatorFeedforward` and `ArmFeedforward` classes that do
step 2 for you. This lesson writes the formulas out so you can see them.

## Things to try

Each of these has a `TRY IT:` comment at the line to change.

- Set the elevator's `kG` to `0` (`Constants.java`). The carriage sags below
  its goal, and the PID has to hold it up on its own, which it does badly.
- Set the arm's `kP` to `0`. Feedforward alone gets it close, because the
  gains came from the same model as the simulator.
- Raise `kMaxVelocity...` and watch the setpoint (blue) and actual (green)
  lines in the graphs pull apart when the motors can't keep up.
- Add a fifth position on the right bumper (U key) in `RobotContainer.java`:
  `driver.rightBumper()`.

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
| `SendableChooser` + `SmartDashboard.putData` | `Selectable` + `Tunables.publish`; `addDefault` / `add` |
| `MathUtil.clamp` | Java's `Math.clamp` |
| `sim.getPositionMeters()`, `getAngleRads()` | `sim.getPosition()`, `getAngle()` |
| `DCMotor.KtNMPerAmp`, `rOhms`, `KvRadPerSecPerVolt` | `DCMotor.Kt`, `R`, `Kv` |
| `TimedRobot.kDefaultPeriod` | `TimedRobot.DEFAULT_PERIOD` |
| Test mode, `testInit()` | Utility mode, `utilityInit()` |

The ideas (subsystems, commands, the control loop) are exactly the same.
