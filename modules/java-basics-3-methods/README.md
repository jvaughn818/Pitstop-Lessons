# Java Basics 3: Methods

> Owner: **Pitstop** · Author: **jvaughn818**

**Lesson 3 of 5.** In lessons 1 and 2 you filled in methods someone else
started. Now you'll write your own. A **method** is a named piece of code you
can call from anywhere, as many times as you like. Robot code is built almost
entirely from them.

## What you'll learn

- How to write a **method**: its return type, name, **parameters** and
  `return`.
- How to **call** a method and use the value it gives back.
- Why robot code is built from small methods with one job each.
- How to write a whole method from scratch and switch on its checks.

## How to read this project

Read the files in this order:

1. **`src/Main.java`**: `main` at the top calls the methods below it. Read
   `main` first, then each method it calls.
2. **`src/Exercises.java`**: your turn. Fill in exercises 1 to 4, then write
   5 and 6 from scratch. `main` at the bottom checks them.
3. **`src/Check.java`**: the code that prints `PASS` or `FAIL`. You don't
   need to change it, and it's built from small `static` methods too.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

Open `src/Main.java` and click **Run**. Read `main` from the top: each line
calls one of the methods below it.

## Writing a method

```java
static double metersPerSecond(double rpm, double wheelDiameterMeters) {
  double rotationsPerSecond = rpm / 60.0;
  return rotationsPerSecond * Math.PI * wheelDiameterMeters;
}
```

| Part | Meaning |
|------|---------|
| `static` | For now, write it on every method. Lesson 4 explains what it means. |
| `double` | The **return type**: what kind of value it gives back. `void` means nothing. |
| `metersPerSecond` | The name. Methods are usually verbs or describe what they give back. |
| `(double rpm, double wheelDiameterMeters)` | The **parameters**: variables the caller fills in. |
| `return ...;` | Gives the value back and ends the method straight away. |

**Calling** it runs the code with values for the parameters, and the call
becomes the value it returned:

```java
double speed = metersPerSecond(500, 0.1);
```

Variables made inside a method (like `rotationsPerSecond`) exist only inside
it. Another method can have its own variable with the same name and they
won't interfere.

## Why bother?

Look at `driveOutput` in `Main`. It doesn't do the deadband itself: it calls
`deadband`, which has one job. Small methods with clear names make code read
like a description of what it does, and when something's wrong, you can test
each piece by itself. That's exactly what `Exercises.java` does with your
methods.

You've been calling methods since lesson 1: `System.out.println(...)` and
`Math.abs(...)` are methods someone else wrote.

## Exercises

Open `src/Exercises.java`. Fill in exercises 1 to 4, and click **Run** in that
file to check them.

Exercises 5 and 6 have no method at all, just a comment saying what to write.
Write the whole method (return type, name, parameters and body) in the space
below the comment. Then find its checks at the bottom of the file and delete
the `//` at the start of each line. If your method's name or parameters don't
match the comment, the editor shows a red squiggle on the check: hover over
it to see what doesn't match.

## Things to try

Each of these has a `TRY IT:` comment at the place to start.

- In `Main.java`, add a `printHeader("Done")` at the end of `main`.
- In `Exercises.java`, `limitStep` from exercise 2 is called a **slew rate limiter**. WPILib has
  one (`SlewRateLimiter`) that robots use so they don't tip over when the
  driver slams the stick forward.
- In `Main.java`, write a method that returns the bigger of three numbers. Can you use
  `Math.max` twice?

Next: **Java Basics 4: Classes and Objects**.
