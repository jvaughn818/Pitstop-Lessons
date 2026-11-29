# Debugging (2027 / SystemCore): answers

Try each bug with the debugger first. The README says which tool finds it.

## Bug 1

`getAutonomousCommand` looks up the chooser's name in `autos`. The chooser
offers **Visit every position**, but `configureAutos` put the routine in the
map as **Visit each position**, so `autos.get(name)` returns `null`, and
calling `asProxy()` on `null` throws. Make the two names the same.

Better still, write each name once, so they can't disagree:
`String visit = "Visit every position";` and use `visit` in both places. Or
skip the map and use a `Selectable<Command>`, like the Mechanisms lesson.

## Bug 2

`high()` passes `kHighArmRadians` to `position(heightMeters, armDegrees)`.
That constant is 60° already turned into radians (1.047), and `Arm.moveTo`
turns it into radians again, so the arm goes to 1.047°: level. In
`Constants.Positions`, replace it with `kHighArmDegrees = 60.0`, like the
other positions.

Put the unit in every name, as this code does. The bug is easy to see once
you notice a `Radians` going into a `Degrees`.

## Bug 3

In `Elevator.periodic()` the voltage is clamped to `0.0` to `12.0`. Coming
down, the controller asks for a negative voltage to drive the carriage down,
and the clamp turns it into `0`. With the motors at zero, the elevator only
comes down as fast as gravity can push it through the gearbox. The comment
was right, but a battery can give **-12** volts too. Change it to `-12.0, 12.0`.
