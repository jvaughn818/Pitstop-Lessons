// Pitstop training lesson: Testing (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.util;

// assertEquals is a static method of JUnit's Assertions class. The static import lets the tests
// write assertEquals(...) instead of Assertions.assertEquals(...).
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

/**
 * Tests for {@link DriverInput}. Each method marked {@code @Test} is one test. JUnit runs them all
 * and reports which passed and which failed.
 *
 * <p>A test class lives in {@code src/test/java}, in the same package as the class it tests
 * ({@code first.robot.util}), and is named after it with {@code Test} on the end. Gradle runs every
 * test when you click <b>Build</b>; none of this is deployed to the robot.
 *
 * <p>Every test follows the same shape: call the code with an input you chose, then <b>assert</b>
 * what the answer should be. An assert that is wrong throws an error, which fails that one test;
 * the other tests still run. A test with no failed assert passes.
 *
 * <p>The class and its methods need no {@code public}: JUnit finds them on its own.
 */
class DriverInputTest {
  // How close two doubles have to be to count as equal. Math on doubles is rarely exact.
  private static final double kTolerance = 1e-9;

  // The method name says what should be true, so a failing test's name in the console tells you
  // what broke. assertEquals takes the expected value first, then the actual one.
  @Test
  void insideTheDeadbandIsZero() {
    assertEquals(0.0, DriverInput.deadband(0.05, 0.1), kTolerance);
    assertEquals(0.0, DriverInput.deadband(-0.05, 0.1), kTolerance);
  }

  @Test
  void aFullPushIsStillFull() {
    assertEquals(1.0, DriverInput.deadband(1.0, 0.1), kTolerance);
    assertEquals(-1.0, DriverInput.deadband(-1.0, 0.1), kTolerance);
  }

  @Test
  void theRestOfTheRangeIsStretched() {
    // Halfway between the deadband (0.1) and a full push (1.0) should give 0.5.
    assertEquals(0.5, DriverInput.deadband(0.55, 0.1), kTolerance);
  }

  // A test does not have to know the exact answer: this one checks a rule (the stick behaves the
  // same both ways) by comparing two calls with each other.
  @Test
  void pullingBackMirrorsPushingForward() {
    assertEquals(-DriverInput.deadband(0.55, 0.1), DriverInput.deadband(-0.55, 0.1), kTolerance);
  }

  // Part 2: write your own tests for DriverInput.squareKeepSign here. Copy one of the tests
  // above, rename it, and change what it checks.
}
