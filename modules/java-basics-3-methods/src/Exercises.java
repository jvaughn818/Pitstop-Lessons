// Pitstop training lesson: Java Basics 3: Methods
// Owner: Pitstop | Author: jvaughn818

/**
 * Lesson 3 exercises. Exercises 1 to 4 have their method already declared: fill in the body.
 * Exercises 5 and 6 are yours to write from scratch. Click Run in this file to check.
 *
 * <p>Read it after Main.java. Check.java does the checking.
 */
public class Exercises {

  // Exercise 1 is how robot code decides a mechanism has arrived: positions are never exactly
  // equal, so "close enough" means within a tolerance.
  /** 1. True when {@code position} is within {@code tolerance} of {@code target}, either side. */
  static boolean atTarget(double position, double target, double tolerance) {
    return false; // TODO
  }

  // TRY IT: once exercise 2 passes, look up WPILib's SlewRateLimiter. It does the same job, and
  // robots use it so they don't tip over when the driver slams the stick forward.
  /**
   * 2. A drive motor shouldn't go from stopped to full speed in one loop. Return {@code target},
   * but no more than {@code maxStep} away from {@code current}: limitStep(0, 1, 0.2) is 0.2, and
   * limitStep(0.5, 0.6, 0.2) is 0.6.
   */
  static double limitStep(double current, double target, double maxStep) {
    return -1.0; // TODO
  }

  // WPILib's math uses radians for angles; people think in degrees. Robot code converts at the
  // edges, where numbers come in from people or go out to them.
  /**
   * 3. Convert degrees to radians: multiply by pi and divide by 180. (Java has Math.toRadians,
   * but write it yourself.)
   */
  static double degreesToRadians(double degrees) {
    return -1.0; // TODO
  }

  /**
   * 4. How far apart two points on the field are. Use the {@link #square} helper below and
   * Math.sqrt: the distance is the square root of (x2 - x1)^2 + (y2 - y1)^2.
   */
  static double distance(double x1, double y1, double x2, double y2) {
    return -1.0; // TODO
  }

  // A helper: a method other methods call, so the same small job is written once.
  static double square(double x) {
    return x * x;
  }

  // For 5 and 6 you write the whole thing: return type, name, parameters in parentheses, and a
  // body in { }. Look at the methods above, and at Main.java, for the shape.

  // 5. Write a method named percent that takes two doubles, part and whole, and returns part as a
  //    percentage of whole: percent(3, 4) is 75.0. Then uncomment its checks in main.

  // 6. Write a method named describeMatch that takes two ints, ourScore and theirScore, and
  //    returns "win", "loss" or "tie". Then uncomment its checks in main.

  // ---------------------------------------------------------------------------------------------
  // The checks. Uncomment the ones for exercises 5 and 6 (remove the // at the start) once you've
  // written those methods.

  public static void main(String[] args) {
    Check.equal("1. atTarget(1.02, 1.0, 0.05)", atTarget(1.02, 1.0, 0.05), true);
    Check.equal("1. atTarget(0.97, 1.0, 0.05)", atTarget(0.97, 1.0, 0.05), true);
    Check.equal("1. atTarget(0.9, 1.0, 0.05) is false", atTarget(0.9, 1.0, 0.05), false);
    Check.equal("1. atTarget(1.2, 1.0, 0.05) is false", atTarget(1.2, 1.0, 0.05), false);
    Check.near("2. limitStep(0, 1, 0.2) is 0.2", limitStep(0, 1, 0.2), 0.2);
    Check.near("2. limitStep(0.5, 0.6, 0.2) is 0.6", limitStep(0.5, 0.6, 0.2), 0.6);
    Check.near("2. limitStep(0, -1, 0.25) is -0.25", limitStep(0, -1, 0.25), -0.25);
    Check.near("3. degreesToRadians(180) is pi", degreesToRadians(180), Math.PI);
    Check.near("3. degreesToRadians(90) is pi / 2", degreesToRadians(90), Math.PI / 2);
    Check.near("4. distance(0, 0, 3, 4) is 5", distance(0, 0, 3, 4), 5.0);
    Check.near("4. distance(1, 5, 1, 2) is 3", distance(1, 5, 1, 2), 3.0);
    // Check.near("5. percent(3, 4) is 75", percent(3, 4), 75.0);
    // Check.near("5. percent(1, 8) is 12.5", percent(1, 8), 12.5);
    // Check.equal("6. describeMatch(80, 65)", describeMatch(80, 65), "win");
    // Check.equal("6. describeMatch(40, 72)", describeMatch(40, 72), "loss");
    // Check.equal("6. describeMatch(50, 50)", describeMatch(50, 50), "tie");
    Check.summary();
  }
}
