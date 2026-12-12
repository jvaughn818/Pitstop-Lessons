# Testing (2027 / SystemCore)

> Owner: **Pitstop** · Author: **jvaughn818**

**After the Debugging lesson.** Debugging finds a bug after you've seen the
robot misbehave. **Tests** find it before: small pieces of code that run your
robot code and check the answers, every time you build. This lesson uses
**JUnit 5**, which WPILib projects already include. It runs on **Java 25**
and WPILib 2027 (still in alpha).

The robot is the elevator and arm from the Mechanisms lesson, plus a small
`util/DriverInput` class with joystick helpers that a drive team asked for.

## What you'll learn

- How a **JUnit 5** test is built: `@Test` methods, asserts and tolerances.
- How to read a failing test's message and stack trace to find what broke.
- How to write your own tests, and check that they can actually fail.
- How to test a real **subsystem** in simulation, with no robot and no
  Driver Station, using `@BeforeEach`, `@AfterEach` and a fake robot loop.

## How to read this project

The robot code is the Mechanisms robot, with the same command-based shape. The
tests sit beside it in `src/test/java`, in the same packages as the code they
test.

```text
src/main/java/first/
  Main.java            starts WPILib, which creates Robot
   └─ robot/Robot.java  the lifecycle: runs the CommandScheduler every 20 ms
       └─ robot/RobotContainer.java   builds the robot: subsystems, buttons, autos
           ├─ robot/subsystems/Elevator.java   a mechanism: owns its motor, hands out commands
           ├─ robot/subsystems/Arm.java        the same pattern, plus gravity that depends on angle
           └─ robot/MechanismView.java         draws the robot for AdvantageScope
  robot/Constants.java       every number that describes the robot, in one place
  robot/util/DriverInput.java   plain-Java joystick helpers (Parts 1 and 2)

src/test/java/first/robot/
  util/DriverInputTest.java       tests for DriverInput (Parts 1 and 2)
  subsystems/ElevatorTest.java    tests the real Elevator in simulation (Part 3)
```

1. **`util/DriverInput.java`**: two small methods with no robot in them, the
   easiest kind of code to test.
2. **`util/DriverInputTest.java`**: what a test looks like, one `@Test` per
   rule the code should follow.
3. **`subsystems/ElevatorTest.java`**: setting up a subsystem before each
   test, running the robot loop, and cleaning up after.
4. **`subsystems/Elevator.java`** and **`Constants.java`**: the code
   `ElevatorTest` checks. The Mechanisms lesson explains them.
5. **`RobotContainer.java`**, **`Robot.java`** and **`Main.java`**: the rest of
   the robot. No tests use them.

Comments marked **`TRY IT:`** point at the experiments in *Things to try*.
Search for `TRY IT` to find them all.

## Running it

### Running the tests

Click the **▾** beside **Start** and choose **Build**. That runs
`./gradlew build`, which compiles the robot and runs every test in
`src/test/java`. The console shows one line per test:

```text
DriverInputTest > insideTheDeadbandIsZero() PASSED
DriverInputTest > aFullPushIsStillFull() FAILED
    org.opentest4j.AssertionFailedError: expected: <-1.0> but was: <-1.2222222222222223>
```

A simulation test may also print `CommandScheduler loop overrun` (sometimes
with a stack trace). That's harmless: the first loop of a test is slow while
Java warms up. Only `FAILED` matters.

If any test fails, the build ends with **BUILD FAILED** and the Console's
**Code** badge says **Build failed**. That's expected here: a test caught
something. Click **Start** as
usual to run the robot; it runs even while tests fail.

## How it works

### How a test works

Open `src/test/java/first/robot/util/DriverInputTest.java`:

```java
@Test
void aFullPushIsStillFull() {
  assertEquals(1.0, DriverInput.deadband(1.0, 0.1), kTolerance);
  assertEquals(-1.0, DriverInput.deadband(-1.0, 0.1), kTolerance);
}
```

- `@Test` marks a method JUnit should run. The name says what should be true.
- `assertEquals(expected, actual, tolerance)` fails the test if `actual` is
  further than `tolerance` from `expected`. Math on `double`s is rarely exact,
  so always give a tolerance.
- Other checks: `assertTrue(...)`, `assertFalse(...)`, `assertThrows(...)`.

Tests live in `src/test/java`, in the same package as the code they test.
They are never deployed to the robot.

## Part 1: Make the tests pass

Choose **Build** from the **▾** beside **Start**. Two of `DriverInputTest`'s
four tests fail.

Read the failure: the test name says what should happen, `expected` is what
the test wanted and `was` is what the code gave. Below that is a stack
trace. Skip JUnit's own `org.junit` lines: the first line with
`first.robot.util.DriverInputTest` in it says which line of the test failed.

Both failures are about negative numbers. Fix `DriverInput.deadband` in
`src/main/java/first/robot/util/DriverInput.java` (not the tests!) and run
**▾ → Build** again until every test passes. `Math.abs` and `Math.copySign` help.

## Part 2: Write your own tests

`DriverInput.squareKeepSign` has no tests yet. Its comment says what it
should do. At the bottom of `DriverInputTest`, add tests that check:

- `0.5` gives `0.25`;
- `-0.5` gives `-0.25` (the sign is kept);
- a full push, `1.0` and `-1.0`, is still full;
- `0.0` gives `0.0`.

Copy an existing test, rename it, and change what it checks, then run **▾ → Build**. To check
that a test can actually fail, break `squareKeepSign` on purpose (return
`value * value`), run **▾ → Build**, see your test fail, then put it back.

## Part 3: Test a subsystem in simulation

Open `src/test/java/first/robot/subsystems/ElevatorTest.java`. These tests use
the real `Elevator` subsystem and WPILib's simulator, with no robot and no
Driver Station:

- `setUp()` (marked `@BeforeEach`) runs before every test. It starts the
  simulated hardware, enables the robot, and builds a fresh `Elevator`.
- `runFor(seconds)` plays the robot's 20 ms loop: the command scheduler,
  the subsystem's `periodic()` and the simulator. Two seconds of robot time
  take a few milliseconds.
- `reachesTheTopWithinTwoSeconds` schedules `moveTo`, runs for 2 seconds, and
  checks the height and that the command finished.
- `tearDown()` (marked `@AfterEach`) clears the scheduler so the next test
  starts clean.

Write `comesBackDownWithinTwoSeconds`: raise the elevator to the top, then
check that `moveTo(0.0)` brings it back down within two seconds.

Then see it earn its keep. In `Elevator.periodic()`, change the clamp to
`Math.clamp(feedforward + feedback, 0.0, 12.0)`, the bug from the
Debugging lesson, and run **▾ → Build**. Your test catches it without anyone
pressing a button. Put the clamp back to `-12.0, 12.0`.

## Things to try

Each of these has a `TRY IT:` comment where you start.

- Add a test that `moveTo(5.0)` (higher than the elevator goes) stops at
  `kMaxHeightMeters` instead (`ElevatorTest.java`).
- Write an `ArmTest` that checks the arm can reach 60° within two seconds.
  Arm angles are in radians: use `Units.degreesToRadians`. Start from a copy
  of `ElevatorTest.java`.
- Write the test **first**. Decide what a new `DriverInput.scale(value,
  maxSpeed)` should return, write tests for it, watch them fail, and then
  write the method in `util/DriverInput.java`. This is called *test-driven
  development*.
- Change the elevator's `kP` in `Constants.java` to `0` and build. Do the
  tests still pass? Why (or why not)? Then try `kG` at `0`.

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
| `edu.wpi.first.hal.HAL`, `edu.wpi.first.wpilibj.simulation` (tests) | `org.wpilib.hardware.hal.HAL`, `org.wpilib.simulation` |
| `HAL.initialize(500, 0)` (tests) | `HAL.initialize()` |

JUnit 5 and the tests themselves are exactly the same.

## Answers

The answers are in `ANSWERS.md`. Only open it once you've tried.
