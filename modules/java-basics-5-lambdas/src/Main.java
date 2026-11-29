// Pitstop training lesson: Java Basics 5: Lambdas
// Owner: Pitstop | Author: jvaughn818

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.DoubleUnaryOperator;

/**
 * Lesson 5: lambdas. A lambda is a piece of code you can store in a variable or hand to a method,
 * to run later. Command-based robot code uses them everywhere. Click Run and read along.
 *
 * <p>Read this file first. It uses Button.java and Joystick.java, pretend versions of a real
 * controller, so you can see what the robot library does with the lambdas you give it.
 */
public class Main {
  public static void main(String[] args) {
    // --- 1. A lambda is code stored for later. ---
    // () -> ... is a lambda that takes nothing. A Runnable is "code you can run()".
    // Making the lambda runs nothing; each greet.run() runs it once.
    Runnable greet = () -> System.out.println("Hello from a lambda");
    System.out.println("Nothing has been printed by greet yet...");
    greet.run();
    greet.run();

    // --- 2. Handing code to someone else, to run when something happens. ---
    // Robot code does exactly this: driver.a().onTrue(elevator.raise());
    Button a = new Button("A");
    a.onPress(() -> System.out.println("Raise the elevator"));
    a.onPress(Main::celebrate); // a method reference: "call Main.celebrate()"
    // TRY IT: give button a a third action that prints the stick's position. Does it print the
    // position when you call onPress, or when you press?
    System.out.println("Buttons are set up. Now the match starts.");
    a.press();
    a.press();

    // --- 3. A value or a supplier? ---
    // A DoubleSupplier is "code that gives back a double". The difference matters a lot.
    Joystick stick = new Joystick();
    // TRY IT: make a Button b, and use it to call stick.setY(0).
    stick.setY(0.5);

    System.out.println();
    System.out.println("Passing the stick's value: read once, before the loops start");
    // value is read here, once. The lambda only remembers the number it got, so it keeps giving
    // 0.5 however far the stick moves.
    double value = stick.getY();
    driveThreeLoops(() -> value, stick);

    stick.setY(0.5);
    System.out.println("Passing a supplier: read again every loop");
    // This lambda remembers the stick, not a number, so it asks the stick again every time. Drive
    // commands need this: () -> driver.getLeftY(), not driver.getLeftY().
    driveThreeLoops(() -> stick.getY(), stick);
    // stick::getY means the same as () -> stick.getY().

    // --- 4. Lambdas with parameters. ---
    // A DoubleUnaryOperator takes a double and gives one back. x is the parameter's name, like a
    // method's parameter; you call it with applyAsDouble.
    DoubleUnaryOperator square = x -> x * x;
    System.out.println();
    System.out.println("0.5 squared is " + square.applyAsDouble(0.5));

    // Longer lambdas use { } and return, like a method.
    DoubleUnaryOperator deadband =
        x -> {
          if (Math.abs(x) < 0.1) {
            return 0.0;
          }
          return x;
        };
    System.out.println("deadband(0.05) is " + deadband.applyAsDouble(0.05));

    // --- 5. Conditions as lambdas. ---
    // A BooleanSupplier gives back true or false. Robot code's Trigger is built on one: the
    // scheduler asks it every loop and starts a command when the answer changes.
    BooleanSupplier pushedHard = () -> Math.abs(stick.getY()) > 0.9;
    stick.setY(0.3);
    System.out.println("Pushed hard at 0.3? " + pushedHard.getAsBoolean());
    stick.setY(1.0);
    System.out.println("Pushed hard at 1.0? " + pushedHard.getAsBoolean());
  }

  // Main::celebrate in section 2 refers to this method without calling it.
  static void celebrate() {
    System.out.println("Woo!");
  }

  /**
   * Drives for three loops at whatever {@code speed} says. Meanwhile the driver pushes the stick
   * further forward.
   */
  static void driveThreeLoops(DoubleSupplier speed, Joystick stick) {
    for (int loop = 1; loop <= 3; loop++) {
      System.out.println("  loop " + loop + ": drive at " + speed.getAsDouble());
      stick.setY(stick.getY() + 0.25); // the driver pushes the stick further
    }
  }

  // TRY IT: write static DoubleSupplier clamped(DoubleSupplier input) here, that keeps the value
  // between -1 and 1.
}
