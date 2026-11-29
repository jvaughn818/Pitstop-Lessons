// Pitstop training lesson: Java Basics 2: Decisions and Loops
// Owner: Pitstop | Author: jvaughn818

/**
 * Checks your answers in Exercises.java and prints PASS or FAIL for each one. You don't need to
 * change this file.
 *
 * <p>It's the last file to read: a tiny test framework. Robot projects check their code the same
 * way with JUnit tests (see the Testing lesson), which compare what the code gave back with what it
 * should have given back.
 */
public final class Check {
  // static fields: one count shared by every check in the program, not one per object.
  private static int passed = 0;
  private static int total = 0;

  // A private constructor means nobody can write "new Check()". Every method here is static, so
  // there is never a reason to make a Check object.
  private Check() {}

  /** Passes when {@code actual} equals {@code expected}. */
  public static void equal(String what, Object actual, Object expected) {
    // equals compares the values. == would compare whether they're the same object in memory,
    // which isn't what you want for text.
    record(what, expected.equals(actual), expected, actual);
  }

  /** Passes when two decimal numbers are equal, give or take a tiny rounding error. */
  public static void near(String what, double actual, double expected) {
    // Decimals are stored in binary, so 0.1 + 0.2 isn't exactly 0.3. Anything closer than
    // 0.000001 (1e-6) counts as equal.
    record(what, Math.abs(actual - expected) < 1e-6, expected, actual);
  }

  private static void record(String what, boolean ok, Object expected, Object actual) {
    total++;
    if (ok) {
      passed++;
      System.out.println("PASS  " + what);
    } else {
      System.out.println(
          "FAIL  " + what + ": expected " + show(expected) + ", got " + show(actual));
    }
  }

  /** Puts text in quotes so an empty answer is still visible. */
  private static String show(Object value) {
    return value instanceof String ? "\"" + value + "\"" : String.valueOf(value);
  }

  /** Prints how many checks passed. Call it last. */
  public static void summary() {
    System.out.println();
    if (passed == total) {
      System.out.println("All " + total + " checks pass. Nice work!");
    } else {
      System.out.println(passed + " of " + total + " checks pass. Keep going!");
    }
  }
}
