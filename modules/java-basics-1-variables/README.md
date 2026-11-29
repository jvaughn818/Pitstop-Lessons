# Java Basics 1: Variables and Math

> Owner: **Pitstop** · Author: **jvaughn818**

**Lesson 1 of 5.** Robot code is Java, so these five short lessons teach the
Java you'll need first. No robot yet: you write code, click **Run**, and read
what it prints. This one covers variables, types and math.

## What you'll learn

- How to store values in **variables**, and the four **types** you'll use
  most: `int`, `double`, `boolean` and `String`.
- How to make a **constant** with `final`, the way robot code does.
- How Java does **math**, including the `int` division trap and `%`.
- How to fill in an exercise and read its `PASS` / `FAIL` checks.

## How to read this project

Read the files in this order:

1. **`src/Main.java`**: shows each idea once, with comments. Run it and read
   the output next to the code.
2. **`src/Exercises.java`**: your turn. Each method has a `// TODO` for you to
   replace, and `main` at the bottom checks your answers.
3. **`src/Check.java`**: the code that prints `PASS` or `FAIL`. You don't
   need to change it, but it's worth a look once your exercises pass.

Comments marked **`TRY IT:`** point at the experiments below. Search for
`TRY IT` to find them all.

## Running it

1. Open `src/Main.java` in the Explorer on the left.
2. Click **Run** (the ▷ at the top right of the editor, or **Run** just above
   `main`). The output appears in the terminal at the bottom.
3. Read the code and the output side by side. Every printed line comes from a
   `System.out.println(...)`.

## Variables and types

A **variable** is a named box that holds one value:

```java
int teamNumber = 1234;
```

That's the **type** (`int`), the **name** (`teamNumber`), and the starting
**value** (`1234`). Every statement ends with a `;`. The four types you'll use
most:

| Type | Holds | Example |
|------|-------|---------|
| `int` | whole numbers | `int pieces = 7;` |
| `double` | numbers with a decimal point | `double volts = 12.6;` |
| `boolean` | `true` or `false` | `boolean enabled = false;` |
| `String` | text | `String name = "Sparky";` |

You can give a variable a new value (`batteryVolts = batteryVolts - 0.8;`),
but it keeps its type: a `double` can't hold `"hello"`.

`final` makes a **constant**, a value that never changes. Robot code is full
of them, named `kSomething`: `final double kMetersPerInch = 0.0254;`

## Math

`+ - * /` and parentheses work as you'd expect, with one trap: **an `int`
divided by an `int` is an `int`**. `7 / 2` is `3`, not `3.5`. Make one side a
`double` first: `7 / 2.0` or `(double) 7 / 2`. And `%` gives the remainder:
`7 % 2` is `1`.

`Math` has helpers: `Math.PI`, `Math.abs(x)`, `Math.max(a, b)`,
`Math.sqrt(x)`.

`//` starts a **comment**: Java ignores the rest of the line. It's for people
reading the code.

## Exercises

Open `src/Exercises.java`. Each exercise is a small box of code (a
**method**) that receives some values and gives one back with `return`. In
each one, replace the line marked `// TODO` with your answer. For example, a
method that doubles a number would become:

```java
static double doubled(double x) {
  return x * 2;
}
```

Then click **Run** in `Exercises.java`. Each check prints `PASS` or `FAIL`,
with what it expected, so you can see which ones still need work. Get them
all to pass.

If you see red squiggles and nothing runs, Java couldn't understand the code.
Hover over the squiggle to see why. Usually it's a missing `;` or `"`.

## Things to try

Each of these has a `TRY IT:` comment in `Main.java`.

- In `Main.java`, change `batteryVolts` to an `int`. What does the editor say?
- In `Main.java`, print `0.1 + 0.2`. Computers store decimals in binary, so it isn't quite
  `0.3`. That's why the checks accept answers that are *very* close.
- In `Main.java`, what does `"1" + 2 + 3` print? What about `1 + 2 + "3"`? Java works left to
  right.

Next: **Java Basics 2: Decisions and Loops**.
