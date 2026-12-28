# Motor Controllers: TalonFX and SPARK MAX (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**After Mechanisms (2027).** The same elevator and arm, the same buttons and
the same positions, but now the **motor controllers run the control loops**.
The elevator's Kraken X60 is driven by a CTRE **TalonFX** with Phoenix 6, and
the arm's NEO by a REV **SPARK MAX** with REVLib. The robot code configures
each controller once, then only tells it where to go.

That's how most competition robots drive their mechanisms: the controller
runs its loop about 1000 times a second, right next to the motor, instead of
waiting for the robot code's 50.

It runs on **Java 25** and WPILib 2027 Beta 1, with Phoenix 6 `27.0.0-beta-1`
and REVLib `2027.0.0-beta-1`. All three are in beta, so their APIs may change
before the season release.

## What you'll learn

- How to set up a **TalonFX** and a **SPARK MAX**: CAN IDs, the CAN bus,
  brake mode, the gear ratio, and the gains.
- How **on-controller control** works: Phoenix 6 **Motion Magic** and REV
  **MAXMotion** run the same profile, feedforward and PID you wrote by hand in
  Mechanisms.
- How the two vendors' units differ (drum rotations on the TalonFX, motor
  rotations and RPM on the SPARK MAX) and how to convert.
- How each vendor **simulates** its controller against WPILib's physics
  models.

## How to read this project

Every command-based robot has the same shape. Read the files in this order;
each one has comments explaining how it works. If you've done Mechanisms
(2027), the two subsystems and `Constants` are what changed.

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        the lifecycle: runs the CommandScheduler every 20 ms
     └─ RobotContainer.java   builds the robot: subsystems, buttons, autos
         ├─ subsystems/Elevator.java   TalonFX: configuration, Motion Magic, its sim
         ├─ subsystems/Arm.java        SPARK MAX: configuration, MAXMotion, its sim
         └─ MechanismView.java         draws the robot for AdvantageScope (read last)
Constants.java       CAN IDs, the robot, and each controller's gains in its own units
vendordeps/          Phoenix6-frc2027.1-1-beta-1.json and REVLib-2027.0.0-beta-1.json: the vendor libraries
```

1. **`subsystems/Elevator.java`**: a `TalonFXConfiguration` sent once, then a
   `MotionMagicVoltage` request whenever the goal changes.
2. **`subsystems/Arm.java`**: the same idea with REV's names, a
   `SparkMaxConfig` and `setSetpoint(..., kMAXMotionPositionControl)`.
3. **`Constants.java`**: the gains, converted into each controller's units.
   Compare them with Mechanisms' `Constants`: the numbers come from the same
   motor model.
4. **`RobotContainer.java`**: unchanged from Mechanisms. The commands don't
   know or care who runs the loop.
5. **`Robot.java`**, **`Main.java`** and **`MechanismView.java`**: the same as
   in every project. You rarely edit them.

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

AdvantageScope opens on the **Mechanism** tab. The **Elevator** and **Arm**
tabs graph the actual position (green) against the controller's own plan
(blue, read back from Motion Magic and MAXMotion) and the goal (orange). The
moves look just like Mechanisms', because the limits are the same.

Disable the robot and watch the arm sag. Both controllers are in brake mode,
which on a real robot makes the motors resist turning, but the simulator
doesn't model brake mode.

## How it works

### Command-based in one paragraph

A **subsystem** is a piece of the robot with its own motor controller
(`Elevator`, `Arm`). A **command** is an action that uses one or more
subsystems (`elevator.moveTo(0.7)`). A **trigger** starts a command, here a
button: `driver.y().onTrue(high())`. Every 20 ms, `Robot.robotPeriodic()` runs
the **CommandScheduler**, which calls each subsystem's `periodic()`, starts
commands whose triggers fired, and runs one step of each running command.
`moveTo()` now just sends the controller a new goal and waits until the
mechanism gets there.

### Three ways to talk to a motor controller

Both vendors split the job the same way:

| | TalonFX (Phoenix 6) | SPARK MAX (REVLib) |
|---|---|---|
| Sent once, at startup | `TalonFXConfiguration`, `getConfigurator().apply(...)` | `SparkMaxConfig`, `configure(...)` |
| Sent when the goal changes | `setControl(new MotionMagicVoltage(position))` | `getClosedLoopController().setSetpoint(position, kMAXMotionPositionControl)` |
| Read back | `getPosition()`, `getMotorVoltage()`: `StatusSignal`s | `getEncoder().getPosition()`, `getAppliedOutput()`: `Signal`s |
| Motion profile | Motion Magic: cruise velocity, acceleration | MAXMotion: cruise velocity, max acceleration |
| Gravity feedforward | `kG` with `GravityType.Elevator_Static` | `kCos` (scaled by cos(angle)) with `kCosRatio` |

### The CAN bus

Motor controllers are wired in a chain on a **CAN bus**, and each one has an
**ID** (`kCanId` in `Constants`), set with the vendor's tool (Phoenix Tuner X
or REV Hardware Client). Two devices on one bus can't share an ID. SystemCore
has several CAN ports, so in 2027 every device also names its port:
`CANPort.CAN_S0` here.

### Units

The TalonFX counts turns of its own rotor. With
`Feedback.SensorToMechanismRatio = kGearing`, it reports and is commanded in
turns of the **drum**, so the elevator code converts meters to drum rotations
(`kMetersPerDrumRotation`). Its gains are in volts per drum rotation.

REVLib 2027 has no conversion factors, so the SPARK MAX works in **motor
rotations** and velocities in **RPM**. The arm code converts radians to motor
rotations (`kMotorRotationsPerRadian`), and `kCosRatio = 1/kGearing` tells the
feedforward how to get from motor rotations to arm rotations for its cosine.
For that cosine to be right, the encoder must read 0 with the arm level, which
is why the constructor sets the encoder's starting position.

### Simulation

Each vendor simulates its own controller, and WPILib's physics models
(`ElevatorSim`, `SingleJointedArmSim`) stand in for the mechanism:

- **TalonFX:** `getSimState()` gives the voltage the simulated firmware wants;
  the code feeds it to `ElevatorSim`, then reports the rotor's new position
  and speed back with `setRawRotorPosition` and `setRotorVelocity`.
- **SPARK MAX:** `SparkMaxSim.iterate(velocity, position)` runs one step of
  the simulated firmware, given how fast the motor is spinning and where it
  is, and returns the voltage it decided to drive; the code feeds that to
  `SingleJointedArmSim`. The simulated encoder is
  `getRelativeEncoderSim()`. (Before REVLib 2027 Beta 1, `iterate()` took the
  RPM, the battery voltage and the loop time, and the voltage came from
  `getAppliedOutput()`.)

One surprise: MAXMotion's `allowedProfileError` has to be set
(`kAllowedProfileErrorRotations`). Left at its default, the simulated arm runs
away, because MAXMotion keeps restarting its plan from the arm's own speed.
The stable REVLib 2026 does the same, so it isn't a beta bug.

## Things to try

Each of these has a `TRY IT:` comment at the line to change.

- Set the elevator's `kG` to `0` (`Constants.Elevator`). The carriage sags
  below its goal, and the TalonFX's PID has to hold it up on its own.
- Set the arm's `kP` to `0` (`Constants.Arm`). The SPARK MAX's feedforward
  alone gets it close, because the gains came from the same model as the
  simulator.
- Raise the elevator's cruise velocity (`kCruiseRotationsPerSecond`) and watch
  the plan (blue) and actual (green) pull apart when the motor can't keep up.
- Add a fifth position on the right bumper (U key) in `RobotContainer.java`:
  `driver.rightBumper()`. Nothing about the controllers changes.

## What's different from the 2026 version

This lesson only exists for 2027. Compared with WPILib 2026 (and the 2026
Mechanisms lesson), every change is marked in the code with a
**`Changed in 2027:`** comment:

| 2026 | 2027 |
|------|------|
| `frc.robot` package | `first.robot` (and `first.Main`) |
| `edu.wpi.first.wpilibj...` imports | `org.wpilib...` (`org.wpilib.framework`, `org.wpilib.math`, ...) |
| `edu.wpi.first.wpilibj2.command` | `org.wpilib.command2` |
| `new TalonFX(id)` | `new TalonFX(id, new CANBus(CANPort.CAN_S0))` |
| `new SparkMax(id, MotorType.kBrushless)` | `new SparkMax(CANPort.CAN_S0, id, MotorType.kBrushless)` |
| `SendableChooser` + `SmartDashboard.putData` | `Selectable` + `Tunables.publish`; `addDefault` / `add` |
| `SmartDashboard.putData(mechanism)` | `Telemetry.log("Mechanism", mechanism)` every loop |
| Test mode, `testInit()` | Utility mode, `utilityInit()` |

REVLib itself changed a lot since 2025, and the comments in `Arm.java` say
what the older names were: readings are `Signal`s (read with `get()`),
`setReference` became `setSetpoint`, `maxVelocity` became `cruiseVelocity`,
conversion factors are gone, and the SPARK MAX now holds gravity feedforward
(`kCos`) itself.

The ideas (motion profile, feedforward, feedback) are exactly the same as in
Mechanisms; only who runs them moved.
