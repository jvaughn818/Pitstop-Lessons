# Sensors: Encoders, Gyro and Limit Switch (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**After Robot Starter (2027).** A robot only knows what its sensors tell it.
This one is a simple tank drive, like the kit of parts robot, with the three
sensors almost every FRC robot has: **encoders** that measure how far the
wheels roll, a **gyro** that measures which way the robot faces, and a **limit
switch** that tells the intake it's holding a game piece. Every sensor uses
WPILib's real sensor class, fed by WPILib's simulator, so this code would read
real sensors on a real robot unchanged. It runs on **Java 25** and WPILib 2027
(in beta), and needs no vendor libraries.

## What you'll learn

- How an **encoder** turns pulses into meters, and how a command can stop when
  the robot has driven far enough.
- How a **gyro** measures heading, and why turning by the gyro beats turning by
  the wheels.
- How **odometry** combines both into the robot's position on the field, and
  how a wrong number in your code makes the robot lost.
- How a **limit switch** reads, why switches **bounce**, and how a
  **Debouncer** fixes it.
- How to make a **trigger from a sensor**, not just a button.

## How to read this project

```text
Main.java            starts WPILib, which creates Robot
 └─ Robot.java        the lifecycle: runs the CommandScheduler every 20 ms
     └─ RobotContainer.java   builds the robot: subsystems, buttons, sensor triggers, autos
         ├─ subsystems/Drivetrain.java   the encoders, the gyro and odometry
         └─ subsystems/Intake.java       the rollers and the limit switch
Constants.java       every number that describes the robot, sensor ports included
```

1. **`RobotContainer.java`** first: the controls, the trigger made from the
   limit switch, and the autos, each of which uses a different sensor.
2. **`subsystems/Drivetrain.java`**: the sensors at the top, then the commands
   that use them, `driveDistance` (encoders) and `turnBy` (gyro).
3. **`subsystems/Intake.java`**: the limit switch and its debouncer.
4. **`Constants.java`**: the sensor ports, the wheel size and the gains you'll
   change in *Things to try*.

Every subsystem ends with `simulationPeriodic()`, which plays the real world's
part: it works out what each sensor would read and writes it through WPILib's
`...Sim` classes. Read it last. The rest of the code can't tell the difference.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

1. Click **Start**. The first build takes a minute.
2. Choose **Teleop** and click **Enable**, then drive:

| Control | Gamepad | Keyboard |
|---------|---------|----------|
| Drive forward and back | Left stick up/down | W S |
| Turn | Right stick left/right | ← → |
| Run the intake until it has a piece | A | K |
| Eject the piece | B | L |
| Turn 90° left, by the gyro | X | J |
| Put the robot back on its starting spot | Y | I |

Click the Driver Station first so it gets the keys. Or pick an auto in the
**Auto** tab and enable **Auto**:

| Auto | Sensors it uses |
|------|-----------------|
| Drive 2 m | Encoders, plus the gyro to drive straight |
| Turn 90 degrees | Gyro |
| Drive a square | Encoders and gyro, four times |
| Grab a piece and back up | All three |

AdvantageScope opens on the **Field** tab: the solid robot is where
**odometry** thinks the robot is, and the ghost is where the simulated robot
really is. They should stay together. The **Encoders**, **Gyro** and **Limit
switch** tabs graph each sensor against its goal.

Each auto starts the robot from the same spot, 2 m out from the blue wall.

## How it works

### Encoders: how far?

An encoder on each side's wheel shaft sends **pulses** as the shaft turns:
2048 per turn here. `setDistancePerPulse(kMetersPerPulse)` tells it how far
the robot rolls per pulse (the wheel's circumference ÷ 2048), and from then on
`getDistance()` returns meters. The **Encoders** tab shows both: `LeftCount` is
what the encoder really measures, `LeftMeters` is that count times
`kMetersPerPulse`.

`driveDistance(2.0)` remembers where the encoders were when it started, drives
harder the further there is to go (`kDistanceP` volts per meter), and finishes
once it's within 3 cm and stopped.

### Gyro: which way?

SystemCore has a gyro built in, `OnboardIMU`. A gyro reads 0 when it turns on
and measures how far the robot has turned since; counterclockwise is positive.
Wheels slip when a robot turns, so the gyro, not the encoders, is the one to
trust for heading.

The gyro does two jobs here:

- **Turning:** `turnBy(90)` uses a `PIDController` on the gyro's heading.
  `enableContinuousInput` tells it angles wrap around, so it never turns the
  long way round.
- **Driving straight:** while `driveDistance` drives, it compares the gyro
  with the heading it started on and pushes one side harder to steer back
  (`kHeadingP`). Real drivetrains are never perfectly matched, so without this
  every robot drifts.

### Odometry: where?

Every loop, `DifferentialDriveOdometry` takes how far each side rolled since
last loop and the gyro's heading, works out how far the robot moved and in
which direction, and adds it to the robot's position. That's the solid robot
on the Field tab. It can only be as good as the sensors: if the encoders read
wrong, the robot gets lost, and nothing in the code can tell.

### Limit switch: is it there?

A limit switch is a `DigitalInput`: pressed or not. Most are wired so they read
`true` when **not** pressed, so `Intake.switchPressed()` flips the reading once
and the rest of the code reads naturally. Beam-break sensors and magnetic
sensors are `DigitalInput`s too.

When a switch's metal contacts close they **bounce** for a few milliseconds,
reading pressed, not pressed, pressed. The simulated switch bounces as well;
look closely at `SwitchPressed` in the **Limit switch** tab. A `Debouncer`
only believes a change once it has lasted `kDebounceSeconds` (0.1 s), so
`HasPiece` changes once per pickup.

`new Trigger(intake::hasPiece).onTrue(...)` turns the sensor into a trigger,
exactly like a button: it prints "Got a game piece!" in the Console each time
the intake gets one. `intake()` uses the sensor too: `.until(this::hasPiece)`
stops the rollers by themselves.

## Things to try

Each of these has a `TRY IT:` comment at the line to change.

- Set `kWheelDiameterMeters` to 3 inches, as if you'd measured the wheel's
  radius instead of its diameter, and run **Drive 2 m**. The encoders now say
  every meter is half a meter, so the robot really drives 4 m while odometry
  thinks it went 2: the solid robot and the ghost come apart.
- Set `kSimRightSideStrength` to 0.8 (a weaker right side), then run **Drive
  2 m** with `kHeadingP` at 6 and at 0. Without the gyro's help the robot
  curves right, about 40° off course.
- Set `kTurnD` to 0 and run **Turn 90 degrees**. The robot no longer brakes,
  so it swings a couple of degrees past 90 before settling.
- Change `intake::hasPiece` to `intake::switchPressed` in `RobotContainer.java`
  and pick up a piece. "Got a game piece!" prints once per bounce. Or set
  `kDebounceSeconds` to 0 for the same effect.
- Add a **Drive a triangle** auto: three 1.5 m sides and three 120° turns.

## What's different from the 2026 version

Every change is marked in the code with a **`Changed in 2027:`** comment.

| 2026 | 2027 |
|------|------|
| `Encoder`, `EncoderSim` (`edu.wpi.first.wpilibj`) | `QuadratureEncoder`, `QuadratureEncoderSim` (`org.wpilib.hardware.rotation`, `org.wpilib.simulation`) |
| A gyro you buy (Pigeon 2, navX, `ADXRS450_Gyro`) | SystemCore's built-in `OnboardIMU`, simulated by `OnboardIMUSim` |
| `edu.wpi.first.wpilibj.DigitalInput` | `org.wpilib.hardware.discrete.DigitalInput` |
| `edu.wpi.first.math.filter.Debouncer` | `org.wpilib.math.filter.Debouncer` |
| `frc.robot` package, `edu.wpi.first...` imports | `first.robot`, `org.wpilib...` imports |
| `SendableChooser` + `SmartDashboard.putData` | `Selectable` + `Tunables.publish` |
| NetworkTables publishers | `Telemetry.log(...)`, under `/Telemetry/` |
| Field origin in the blue corner, +x toward red | Field origin in the center, +x toward blue |

There are no motor controller objects here: like the other WPILib-only
lessons, this one sends each side's voltage straight to the simulator. On a
real robot that voltage would go to motor controllers, usually through a
vendor library: see the **Motor Controllers (2027)** lesson.
