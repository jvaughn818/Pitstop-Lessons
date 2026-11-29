// Pitstop training lesson: Testing (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.util;

/**
 * Helpers that turn raw joystick readings (-1 to 1) into something nicer to drive with. A drive
 * team asked for these; the tests in {@code src/test/java} check that they do what they say.
 *
 * <p>This class is plain Java: no motors, no WPILib, no robot. That makes it the easiest kind of
 * code to test, because a test can call a method with a number and check the number it gets back.
 * Its tests are in the same package, in the test folder:
 * {@code src/test/java/first/robot/util/DriverInputTest.java}.
 *
 * <p>The methods are {@code static}, so you call them on the class ({@code
 * DriverInput.deadband(x, 0.1)}) without making a {@code DriverInput} first. The private
 * constructor stops anyone from making one.
 */
public final class DriverInput {
  private DriverInput() {}

  /**
   * Ignores small stick movements near the middle, where a worn stick never quite reads zero.
   *
   * <p>Anything within {@code deadband} of zero becomes 0. Outside it, the rest of the range is
   * stretched so a full push still gives a full 1 (or -1), with no jump at the edge of the
   * deadband.
   *
   * @param value the stick reading, from -1 to 1
   * @param deadband how far from zero to ignore, from 0 up to (not including) 1
   */
  public static double deadband(double value, double deadband) {
    if (Math.abs(value) < deadband) {
      return 0.0;
    }
    return (value - deadband) / (1.0 - deadband);
  }

  /**
   * Squares the stick reading but keeps its direction, so small pushes give very small speeds
   * (fine control) and a full push is still full speed. For example 0.5 gives 0.25, and -0.5
   * gives -0.25.
   *
   * @param value the stick reading, from -1 to 1
   */
  public static double squareKeepSign(double value) {
    return value * Math.abs(value);
  }

  // TRY IT: test-driven development. Decide what a new scale(value, maxSpeed) should return,
  // write its tests in DriverInputTest first, watch them fail, then write the method here.
}
