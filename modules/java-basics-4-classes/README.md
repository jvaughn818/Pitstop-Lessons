# Java Basics 4: Classes and Objects

> Owner: **Pitstop** · Author: **jvaughn818**

**Lesson 4 of 5.** Every part of a robot program is an **object**: the
drivetrain, the elevator, the controller, the auto chooser. This lesson shows
how to describe a kind of thing once, as a **class**, and then make as many
of them as you need.

## What you'll learn

- How a **class** describes a kind of thing with **fields**, a
  **constructor** and **methods**.
- How `new` makes **objects**, each with its own copy of the fields.
- Why fields are `private`, and what `static` really means.
- How to keep a growing list of objects in an `ArrayList`.
- Why a WPILib **subsystem** looks exactly like this.

## How to read this project

Read the files in this order:

1. **`src/Elevator.java`**: a class, the blueprint for an elevator. Its
   fields, constructor and methods are what every elevator object has.
2. **`src/Main.java`**: makes elevator objects with `new` and drives them
   with a pretend robot loop.
3. **`src/Intake.java`** and **`src/MatchClock.java`**: exercises 1 and 2,
   two classes for you to finish.
4. **`src/Exercises.java`**: exercise 3, plus the checks for all three.
5. **`src/Check.java`**: the code that prints `PASS` or `FAIL`. You don't
   need to change it.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

Open `src/Elevator.java` and `src/Main.java` side by side (drag one tab to
the right), then click **Run** in `Main.java`.

## A class is a blueprint

`Elevator.java` describes what every elevator has and can do:

- **Fields** are the variables each elevator remembers: its `name`,
  `maxHeight`, `height` and `target`. Each object gets its own copy.
- The **constructor** (`public Elevator(String name, double maxHeightMeters)`)
  runs once when an elevator is made, and sets the fields' starting values.
  It has the same name as the class and no return type.
- **Methods** are what you can ask it to do: `setTarget`, `periodic`,
  `getHeight`, `atTarget`. They use the fields directly. Notice they don't
  say `static`.

## Objects are the real things

```java
Elevator left = new Elevator("Left", 1.2);
Elevator right = new Elevator("Right", 0.8);
left.setTarget(1.0);
```

`new` makes an object and runs the constructor. `left.setTarget(1.0)` calls
`setTarget` on the left elevator only: `right` has its own `target` and
doesn't change.

## private and public

The fields are `private`: only code inside `Elevator.java` can read or change
them. Other code has to use the `public` methods, so `setTarget` can make sure
nobody asks for a height the elevator can't reach. Try removing the `//` in
front of `left.height = 5.0;` in `Main` to see the editor refuse.

## static, finally

In lesson 3 every method was `static`. A **static** method or field belongs
to the class itself, not to any one object. That's why you call
`Math.abs(x)` on the class name: there's no "Math object". Methods without
`static` need an object, because they use that object's fields. In
`Elevator`, `kMaxStepMeters` is `static` because it's the same for every
elevator.

## Lists of objects: ArrayList

An array has a fixed size. An `ArrayList` grows as you `add` to it:

```java
ArrayList<Elevator> elevators = new ArrayList<>();
elevators.add(left);
elevators.get(0);   // the first one
elevators.size();   // how many
```

It needs `import java.util.ArrayList;` at the top of the file.

## This is how robot code is built

In a WPILib robot, `Elevator` would be a **subsystem**: a class with private
fields for its motors and sensors, public methods to control it, and a
`periodic()` that runs every loop. `RobotContainer` makes one of each with
`new`. You'll see exactly this shape in the Swerve Drive lesson's
`Drivetrain`.

## Exercises

1. **`Intake.java`**: an intake that holds one piece at a time. You decide
   what fields it needs (hint: is it holding something? how many has it
   scored?), add them, and fill in the methods.
2. **`MatchClock.java`**: a match clock. This time the constructor has a
   `TODO` too: the clock needs to remember how long the match is.
3. **`scoreAll`** in `Exercises.java` uses your `Intake` class.

Click **Run** in `Exercises.java` to check all three. If a check fails, read
its name: they run in order, like a story, so the first failure is usually
the one to fix.

## Things to try

Each of these has a `TRY IT:` comment at the place to start.

- In `Elevator.java`, give `Elevator` a method `isAtTop()` and call it from
  `Main`.
- In `Main.java`, add a `MatchClock`, and print the phase every 5 seconds of a
  match.
- In `Elevator.java`, make `kMaxStepMeters` a field set by the constructor instead, so each
  elevator can have its own speed.

Next: **Java Basics 5: Lambdas**.
