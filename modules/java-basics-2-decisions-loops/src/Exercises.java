// Pitstop training lesson: Java Basics 2: Decisions and Loops
// Owner: Pitstop | Author: jvaughn818

/**
 * Lesson 2 exercises. Replace the code marked TODO in each method, then click Run in this file to
 * check your answers. You'll need more than one line for most of these: write as many as you like
 * before the return.
 *
 * <p>Read it after Main.java, which shows every idea you need. Check.java does the checking.
 */
public class Exercises {

  /**
   * 1. Describe a battery: "good" at 12 volts or more, "low" from 11 up to 12, and "replace" below
   * 11.
   */
  static String batteryStatus(double volts) {
    return ""; // TODO
  }

  // Exercises 2 and 3 are real robot code: every FRC drive command uses a deadband and a clamp
  // on the joystick before it reaches the motors. WPILib has its own versions in MathUtil.
  /**
   * 2. A joystick that's let go doesn't read exactly 0, so robots ignore small values. Return 0 if
   * {@code value} is closer to 0 than {@code band} (on either side), otherwise return it unchanged.
   * Math.abs helps.
   */
  static double deadband(double value, double band) {
    return -1.0; // TODO
  }

  /** 3. Keep {@code value} between {@code min} and {@code max}. */
  static double clamp(double value, double min, double max) {
    return -1.0; // TODO
  }

  // Exercise 4 is a small version of a robot loop: run the same step again and again until a
  // condition says you're done.
  /**
   * 4. An elevator at {@code start} moves up {@code step} every loop. How many loops until it's at
   * or above {@code target}? Use a while loop like the one in Main.
   */
  static int loopsToReach(double start, double target, double step) {
    return -1; // TODO
  }

  /** 5. Add up the whole numbers from 1 to {@code n}. sumTo(4) is 1 + 2 + 3 + 4 = 10. */
  static int sumTo(int n) {
    return -1; // TODO
  }

  // Exercises 6 and 7 go through an array. A swerve drive does this with its four module speeds,
  // for example to slow them all down when one would be asked to go faster than it can.
  /**
   * 6. The fastest module's speed, whichever way it's turning. For {1.5, -3.2, 2.0} that's 3.2:
   * going backwards at 3.2 is faster than forwards at 2.0.
   */
  static double fastestSpeed(double[] speeds) {
    return -1.0; // TODO
  }

  /** 7. How many values in the array are above {@code limit}? */
  static int countAbove(double[] values, double limit) {
    return -1; // TODO
  }

  // ---------------------------------------------------------------------------------------------
  // The checks. You don't need to change anything below this line.
  // Each line calls one of your methods with some values and compares the answer with the right
  // one. "new double[] {...}" makes an array on the spot, to hand to a method.

  public static void main(String[] args) {
    Check.equal("1. batteryStatus(12.4)", batteryStatus(12.4), "good");
    Check.equal("1. batteryStatus(12.0)", batteryStatus(12.0), "good");
    Check.equal("1. batteryStatus(11.5)", batteryStatus(11.5), "low");
    Check.equal("1. batteryStatus(10.9)", batteryStatus(10.9), "replace");
    Check.near("2. deadband(0.05, 0.1) is 0", deadband(0.05, 0.1), 0.0);
    Check.near("2. deadband(-0.05, 0.1) is 0", deadband(-0.05, 0.1), 0.0);
    Check.near("2. deadband(0.5, 0.1) is 0.5", deadband(0.5, 0.1), 0.5);
    Check.near("2. deadband(-0.7, 0.1) is -0.7", deadband(-0.7, 0.1), -0.7);
    Check.near("3. clamp(5, 0, 1) is 1", clamp(5, 0, 1), 1.0);
    Check.near("3. clamp(-2, -1.5, 1) is -1.5", clamp(-2, -1.5, 1), -1.5);
    Check.near("3. clamp(0.3, 0, 1) is 0.3", clamp(0.3, 0, 1), 0.3);
    Check.equal("4. loopsToReach(0, 1, 0.25) is 4", loopsToReach(0, 1, 0.25), 4);
    Check.equal("4. loopsToReach(0, 1, 0.3) is 4", loopsToReach(0, 1, 0.3), 4);
    Check.equal("4. loopsToReach(2, 1, 0.5) is 0", loopsToReach(2, 1, 0.5), 0);
    Check.equal("5. sumTo(4) is 10", sumTo(4), 10);
    Check.equal("5. sumTo(100) is 5050", sumTo(100), 5050);
    Check.near(
        "6. fastestSpeed({1.5, -3.2, 2.0, 0.4}) is 3.2",
        fastestSpeed(new double[] {1.5, -3.2, 2.0, 0.4}),
        3.2);
    Check.near(
        "6. fastestSpeed({0.5, 1.0}) is 1.0", fastestSpeed(new double[] {0.5, 1.0}), 1.0);
    Check.equal(
        "7. countAbove({1, 5, 3, 8}, 2.5) is 3",
        countAbove(new double[] {1, 5, 3, 8}, 2.5),
        3);
    Check.equal("7. countAbove({1, 2}, 5) is 0", countAbove(new double[] {1, 2}, 5), 0);
    Check.summary();
  }
}
