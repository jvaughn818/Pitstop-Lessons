// Pitstop training lesson: Java Basics 4: Classes and Objects
// Owner: Pitstop | Author: jvaughn818

/**
 * Exercise 1: an intake that can hold one game piece at a time, and counts how many it has scored.
 * Add the fields it needs, then fill in the methods. Exercises.java tests it.
 *
 * <p>Use Elevator.java as your model: private fields at the top, public methods that read and
 * change them. A robot's Intake subsystem has this same shape, with a motor and a sensor too.
 */
public class Intake {
  // A field keeps its value between method calls, and each Intake object has its own copy. A
  // variable made inside a method is gone as soon as the method returns.
  // TODO: add fields here. What does an intake need to remember?

  /** Pick up a piece. Returns true if it did, or false if it was already holding one. */
  public boolean pickUp() {
    return false; // TODO
  }

  /** Score the piece it's holding. Returns true if it did, or false if it had nothing to score. */
  public boolean score() {
    return false; // TODO
  }

  /** Whether it's holding a piece. */
  public boolean hasPiece() {
    return false; // TODO
  }

  /** How many pieces this intake has scored. */
  public int getScored() {
    return -1; // TODO
  }
}
