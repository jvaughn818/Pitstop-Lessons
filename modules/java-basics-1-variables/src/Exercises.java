// Pitstop training lesson: Java Basics 1: Variables and Math
// Owner: Pitstop | Author: jvaughn818

/**
 * Lesson 1 exercises. Each exercise is a small box of code (a method) that gets some values and
 * gives one back. Replace the line marked TODO in each with your answer, then open this file and
 * click Run: the checks at the bottom say which ones are right.
 *
 * <p>You'll learn to write these boxes yourself in lesson 3. For now, just change the return line.
 *
 * <p>Read it after Main.java: every exercise uses something Main shows. Check.java does the
 * checking.
 */
public class Exercises {
  // The words in parentheses (like "double inches") are the values each method is given. Use
  // them by name in your answer. The word before the method's name is the type it must give back.

  // Robot code measures in meters, but field drawings and robot specs often use inches.
  /** 1. Convert inches to meters. There are 0.0254 meters in an inch. */
  static double inchesToMeters(double inches) {
    return 0.0; // TODO
  }

  /** 2. How far one turn of a wheel moves the robot: pi times the diameter. Use Math.PI. */
  static double wheelCircumference(double diameter) {
    return 0.0; // TODO
  }

  // A drive motor's encoder counts rotations; this is how robot code turns them into distance.
  /**
   * 3. How far the robot drives when the wheel turns {@code rotations} times. You can use the
   * method from exercise 2: {@code wheelCircumference(diameterMeters)}.
   */
  static double distanceDriven(double rotations, double diameterMeters) {
    return 0.0; // TODO
  }

  /** 4. The average of two whole numbers. The average of 3 and 4 is 3.5, not 3. */
  static double average(int a, int b) {
    return 0.0; // TODO
  }

  /** 5. A label like "Team 1234: Sparky". */
  static String teamLabel(int teamNumber, String robotName) {
    return ""; // TODO
  }

  /** 6. The robot carries {@code perTrip} pieces at a time. How many are left for the last trip? */
  static int piecesLeftOver(int pieces, int perTrip) {
    return 0; // TODO
  }

  /**
   * 7. A battery starts at {@code startVolts} and loses {@code voltsPerMinute} every minute. What
   * is it after {@code minutes}?
   */
  static double batteryAfter(double startVolts, double voltsPerMinute, double minutes) {
    return 0.0; // TODO
  }

  // ---------------------------------------------------------------------------------------------
  // The checks. You don't need to change anything below this line.
  // Each line calls one of your methods with some values and compares the answer with the right
  // one. Check.near allows a tiny rounding error for decimals; Check.equal wants an exact match.

  public static void main(String[] args) {
    Check.near("1. inchesToMeters(10) is 0.254", inchesToMeters(10), 0.254);
    Check.near("1. inchesToMeters(39.37) is about 1", inchesToMeters(39.37), 0.999998);
    Check.near("2. wheelCircumference(4) is 12.566...", wheelCircumference(4), 4 * Math.PI);
    Check.near("3. distanceDriven(10, 0.1) is 3.14159...", distanceDriven(10, 0.1), Math.PI);
    Check.near("4. average(3, 4) is 3.5", average(3, 4), 3.5);
    Check.near("4. average(10, 20) is 15", average(10, 20), 15.0);
    Check.equal("5. teamLabel(1234, \"Sparky\")", teamLabel(1234, "Sparky"), "Team 1234: Sparky");
    Check.equal("5. teamLabel(42, \"Max\")", teamLabel(42, "Max"), "Team 42: Max");
    Check.equal("6. piecesLeftOver(7, 3) is 1", piecesLeftOver(7, 3), 1);
    Check.equal("6. piecesLeftOver(10, 4) is 2", piecesLeftOver(10, 4), 2);
    Check.near("7. batteryAfter(12.6, 0.4, 3) is 11.4", batteryAfter(12.6, 0.4, 3), 11.4);
    Check.summary();
  }
}
