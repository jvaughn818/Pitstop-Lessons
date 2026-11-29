// Pitstop training lesson: Java Basics 3: Methods
// Owner: Pitstop | Author: jvaughn818

/**
 * Lesson 3: methods. A method is a named piece of code you can run (call) from anywhere, as many
 * times as you like. Click Run, then read main from the top: each line calls a method further down.
 *
 * <p>Read this file first, then Exercises.java, where you write methods of your own.
 */
public class Main {
  // A constant every method in this class can use. It sits outside any method, so it belongs to
  // the class; a variable made inside a method only exists inside that method.
  static final double kLoopSeconds = 0.02; // robot code runs every 20 milliseconds

  public static void main(String[] args) {
    // Call a method by its name, with values for its parameters in parentheses.
    printHeader("Wheel speeds");

    // A method that returns a value can be used like the value itself.
    double speed = metersPerSecond(500, 0.1);
    System.out.println("A 0.1 m wheel at 500 RPM: " + speed + " m/s");
    System.out.println("At 800 RPM: " + metersPerSecond(800, 0.1) + " m/s");

    printHeader("Joystick");
    double[] readings = {0.03, 0.5, -0.6, 1.0};
    for (double reading : readings) {
      System.out.println(reading + " -> " + driveOutput(reading));
    }

    printHeader("Time");
    System.out.println("A 15 second auto is " + loopsIn(15) + " loops");
    // TRY IT: add printHeader("Done") here, at the end of main.
  }

  /**
   * Prints a heading. {@code void} means it gives nothing back: it just does something.
   *
   * @param title the text to print
   */
  static void printHeader(String title) {
    System.out.println();
    System.out.println("=== " + title + " ===");
  }

  /**
   * Converts a wheel's speed in rotations per minute to how fast the robot moves.
   *
   * <p>{@code double} before the name is the type it gives back. The parameters in parentheses are
   * variables that get their values from whoever calls it.
   */
  static double metersPerSecond(double rpm, double wheelDiameterMeters) {
    // Motors are rated in rotations per minute; robot code wants meters per second. Dividing by
    // 60.0 (not 60) keeps the answer a double.
    double rotationsPerSecond = rpm / 60.0;
    return rotationsPerSecond * Math.PI * wheelDiameterMeters;
  }

  /**
   * Turns a joystick reading into a motor output. It's built from two smaller methods, each with
   * one job. That's the real reason methods exist: small named pieces are easier to read, test and
   * fix than one long list of steps.
   */
  static double driveOutput(double joystick) {
    double ignoredSmall = deadband(joystick, 0.1);
    return ignoredSmall * Math.abs(ignoredSmall); // squaring gives finer control at low speed
  }

  // Ignore joystick readings too small to be on purpose: a stick that's let go rarely reads
  // exactly 0. return ends the method straight away, so the last line only runs for big values.
  static double deadband(double value, double band) {
    if (Math.abs(value) < band) {
      return 0.0;
    }
    return value;
  }

  /** How many robot loops fit in a number of seconds. */
  static int loopsIn(double seconds) {
    // (int) chops off any decimal part. Math.round rounds to the nearest whole number first.
    return (int) Math.round(seconds / kLoopSeconds);
  }

  // TRY IT: write a method here that returns the bigger of three numbers. Can you use Math.max
  // twice? Then call it from main.
}
