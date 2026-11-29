# Testing (2027 / SystemCore): answers

Try each part first. Building and reading the failures is the lesson.

## Part 1

`deadband` subtracts the deadband from the value, which is right for positive
values and wrong for negative ones: `-1.0` becomes `(-1.0 - 0.1) / 0.9`,
about `-1.22`, instead of `-1.0`. Work on the size of the value and put the
sign back afterwards:

```java
return Math.copySign((Math.abs(value) - deadband) / (1.0 - deadband), value);
```

WPILib's own `MathUtil.applyDeadband` does the same thing.

## Part 2

```java
@Test
void squaringKeepsTheSign() {
  assertEquals(0.25, DriverInput.squareKeepSign(0.5), kTolerance);
  assertEquals(-0.25, DriverInput.squareKeepSign(-0.5), kTolerance);
}

@Test
void squaringKeepsFullAndZero() {
  assertEquals(1.0, DriverInput.squareKeepSign(1.0), kTolerance);
  assertEquals(-1.0, DriverInput.squareKeepSign(-1.0), kTolerance);
  assertEquals(0.0, DriverInput.squareKeepSign(0.0), kTolerance);
}
```

With `return value * value;`, `squaringKeepsTheSign` fails: `-0.5` gives
`0.25`.

## Part 3

```java
@Test
void comesBackDownWithinTwoSeconds() {
  CommandScheduler.getInstance().schedule(elevator.moveTo(kMaxHeightMeters));
  runFor(2.0);

  Command lower = elevator.moveTo(0.0);
  CommandScheduler.getInstance().schedule(lower);
  runFor(2.0);

  assertEquals(0.0, elevator.getHeightMeters(), 0.02);
  assertFalse(lower.isScheduled(), "moveTo should have finished");
}
```

With the `0.0, 12.0` clamp, it fails with the elevator still at about
`1.22` m after two seconds: it has barely moved.
