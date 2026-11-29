// Pitstop training lesson: Java Basics 4: Classes and Objects
// Owner: Pitstop | Author: jvaughn818

/**
 * Exercise 2: a match clock. An FRC match starts with a 15 second autonomous period, then teleop
 * for the rest. Add fields, fill in the constructor, then the methods. Exercises.java tests it.
 *
 * <p>Like Intake.java, but this time the constructor has work to do too. Robot code asks the same
 * questions of the real match timer: how long is left, and are we in auto or teleop?
 */
public class MatchClock {
  // TODO: add fields here.

  // A constructor's parameters, like any method's, only exist while it runs.
  /** Makes a clock for a match that lasts {@code matchSeconds} in total. */
  public MatchClock(double matchSeconds) {
    // TODO
  }

  /** {@code seconds} more of the match has gone by. */
  public void advance(double seconds) {
    // TODO
  }

  /** Seconds left in the match. Never less than 0. */
  public double remaining() {
    return -1.0; // TODO
  }

  /** True once there's no time left. */
  public boolean isOver() {
    return false; // TODO
  }

  /** "auto" for the first 15 seconds, then "teleop" until the time runs out, then "over". */
  public String phase() {
    return ""; // TODO
  }
}
