# Java Basics 2: Decisions and Loops

> Owner: **Pitstop** · Author: **jvaughn818**

**Lesson 2 of 5.** Code that does the same thing every time isn't much use.
This lesson makes it decide (`if`), repeat (`while` and `for`), and work
through a list of values (arrays). Robot code does all three every 20
milliseconds.

## What you'll learn

- How code makes decisions with `if`, `else if` and `else`, and how to
  combine conditions with `&&`, `||` and `!`.
- How to repeat code with `while` and `for` loops, and how to make sure a
  loop stops.
- How to keep a list of values in an **array** and visit each one.
- Two pieces of real robot code: a **deadband** and a **clamp**.

## How to read this project

Read the files in this order:

1. **`src/Main.java`**: one section per idea (if/else, while, for, arrays),
   with comments. Run it and read the output next to the code.
2. **`src/Exercises.java`**: your turn. Replace each `// TODO`; `main` at the
   bottom checks your answers.
3. **`src/Check.java`**: the code that prints `PASS` or `FAIL`. You don't
   need to change it.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

Open `src/Main.java` and click **Run** (▷, top right). Read the output next to
the code, then change the numbers (try `batteryVolts = 10.5`, or a different
`target`) and run it again.

## Deciding: if and else

```java
if (batteryVolts >= 12.0) {
  System.out.println("Battery is good");
} else if (batteryVolts >= 11.0) {
  System.out.println("Battery is low");
} else {
  System.out.println("Battery is too low to play");
}
```

Java checks each condition in order and runs the first block whose condition
is `true`, then skips the rest. The `else` block runs if none were.

A condition is anything that's `true` or `false`:

| Write | Means |
|-------|-------|
| `a == b` | equal (two `=`; one `=` sets a variable) |
| `a != b` | not equal |
| `a < b`, `a <= b`, `a > b`, `a >= b` | less than, at most, and so on |
| `x && y` | both are true |
| `x \|\| y` | at least one is true |
| `!x` | not: flips true and false |

To compare `String`s, use `name.equals("Sparky")`, not `==`.

## Repeating: while and for

A `while` loop repeats its block as long as its condition is true:

```java
while (height < target) {
  height = height + 0.1;
}
```

Something inside has to change, or it never stops. If the terminal keeps
going and never prints a result, you've written a loop that never ends:
click the red square in the editor's toolbar to stop it.

A `for` loop is a `while` loop with a counter built in. Its three parts are
where to start, when to keep going, and what to do after each time around:

```java
for (int second = 1; second <= 3; second++) {
  System.out.println(second);
}
```

## Lists of values: arrays

```java
double[] moduleSpeeds = {1.5, -3.0, 2.0, 0.5};
```

`moduleSpeeds[0]` is the first value (counting starts at **0**), and
`moduleSpeeds.length` is how many there are, so the last is
`moduleSpeeds[moduleSpeeds.length - 1]`. A **for-each** loop visits each one:

```java
for (double speed : moduleSpeeds) {
  total += speed;
}
```

## Exercises

Open `src/Exercises.java`, replace each `// TODO`, and click **Run** in that
file. Most of these need a few lines: write them above the `return`. You can
`return` from inside an `if`, too:

```java
if (volts >= 12.0) {
  return "good";
}
```

Exercises 2 and 3 are real robot code. Every FRC drive command uses a
**deadband** so a joystick that's let go doesn't creep, and a **clamp** so a
motor is never asked for more than it can give.

## Things to try

Each of these has a `TRY IT:` comment in `Main.java`.

- In `Main`, change the elevator's `target` to `0.3`. Why does it print
  `0.30000000000000004`? (It's the same reason as lesson 1's `0.1 + 0.2`.)
- In `Main`, what happens if you print `moduleSpeeds[4]`? Read the error: Java tells you
  which line went wrong.
- In `Main`, write a loop that counts down from 10 to 1 and then prints "Go!".

Next: **Java Basics 3: Methods**.
