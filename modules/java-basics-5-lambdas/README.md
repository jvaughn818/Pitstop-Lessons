# Java Basics 5: Lambdas

> Owner: **Pitstop** · Author: **jvaughn818**

**Lesson 5 of 5.** Robot code is full of lines like these:

```java
drivetrain.driveCommand(() -> -driver.getLeftY() * kMaxSpeed, ...);
driver.a().onTrue(Commands.runOnce(drivetrain::resetHeading));
new Trigger(intake::hasPiece).onFalse(...);
```

The `() ->` and `::` are **lambdas** and **method references**: pieces of
code passed around like values, to be run later. They're the last piece of
Java you need before robot code.

## What you'll learn

- How a **lambda** stores code in a variable to run later.
- How buttons and triggers use lambdas: hand over the code now, it runs when
  something happens.
- The difference between passing a **value** and passing a **supplier** that
  reads it fresh, and why drive commands need the supplier.
- The lambda types you'll meet in robot code, and **method references**
  (`::`).

## How to read this project

Read the files in this order:

1. **`src/Main.java`**: five numbered sections, one idea each. Run it and
   read the output next to the code.
2. **`src/Button.java`** and **`src/Joystick.java`**: the pretend controller
   `Main` uses. `Button` shows what a real button does with the lambdas you
   give it.
3. **`src/Exercises.java`**: your turn. Each method returns a lambda; replace
   each `// TODO`. `main` at the bottom checks your answers.
4. **`src/Check.java`**: the code that prints `PASS` or `FAIL`. You don't
   need to change it.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

Open `src/Main.java` and click **Run**. `Button.java` and `Joystick.java` are
pretend versions of a controller button and a joystick, so you can see how
the real ones work.

## Code stored for later

```java
Runnable greet = () -> System.out.println("Hello from a lambda");
```

This doesn't print anything. It stores the code in `greet`, and the code runs
each time someone calls `greet.run()`. The `()` is the lambda's (empty) list of
parameters and the `->` points at what it does.

That's how buttons work. `a.onPress(...)` in `Main` just remembers the lambda.
It runs later, each time the button is pressed. In robot code,
`driver.a().onTrue(...)` is the same idea.

## A value, or code that gets the value?

This is the part that trips everyone up, so `Main` shows it both ways. A
**`DoubleSupplier`** is code that gives back a `double` when you call
`getAsDouble()`.

```java
double value = stick.getY();
driveThreeLoops(() -> value, stick);        // 0.5, 0.5, 0.5
driveThreeLoops(() -> stick.getY(), stick); // 0.5, 0.75, 1.0
```

The first reads the stick **once**, before driving starts, so the robot never
notices the driver pushing further. The second reads it **every loop**. A
drive command needs the second, which is why robot code passes
`() -> driver.getLeftY()` and not `driver.getLeftY()`.

## The shapes of lambda you'll meet

| Type | Takes | Gives back | Run it with | Robot code example |
|------|-------|------------|-------------|--------------------|
| `Runnable` | nothing | nothing | `run()` | `Commands.runOnce(() -> ...)` |
| `DoubleSupplier` | nothing | a `double` | `getAsDouble()` | a joystick axis for a drive command |
| `BooleanSupplier` | nothing | `true`/`false` | `getAsBoolean()` | `new Trigger(() -> ...)` |
| `DoubleUnaryOperator` | a `double` | a `double` | `applyAsDouble(x)` | input curves |

A lambda with a parameter names it before the arrow: `x -> x * x`. A longer
one uses `{ }` and `return`, like a method.

**Method references** are shorthand for a lambda that just calls one method:
`stick::getY` means `() -> stick.getY()`, and `Main::celebrate` means
`() -> Main.celebrate()`.

A lambda can use variables from around it, but can't change them. Java
insists they're "effectively final" (never reassigned). That's why the checks
in `Exercises.java` count with a one-item array.

## Exercises

Open `src/Exercises.java`. Each method returns a lambda: the `TODO` line
returns one that's the wrong answer, so replace it. Click **Run** in that file
to check.

Exercises 2 and 6 check that your lambda reads its input **fresh** each time,
the value-or-supplier trap from above.

## Things to try

Each of these has a `TRY IT:` comment in `Main.java`.

- In `Main`, give button `a` a third action that prints the stick's position.
  Does it print the position when you call `onPress`, or when you `press`?
- In `Main`, make a `Button b`, and use it to call `stick.setY(0)`.
- In `Main`, write `static DoubleSupplier clamped(DoubleSupplier input)` that keeps the
  value between -1 and 1.

## What's next

That's the Java you need. Next, load **Robot Starter** from **Switch
Project** to learn how a robot program runs in the simulator and the Driver
Station. Then **Swerve Drive (2026)**: open its `RobotContainer.java` and look
for everything from these lessons. The drive command gets three lambdas, each
with a deadband (lesson 2) applied to a joystick read fresh every loop
(lesson 5), and `Drivetrain` is a class with private fields and a
`periodic()` (lesson 4).
