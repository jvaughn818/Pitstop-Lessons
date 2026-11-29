// Pitstop training lesson: Java Basics 4: Classes and Objects
// Owner: Pitstop | Author: jvaughn818

/**
 * A simulated elevator. This file is a class: a blueprint. Main.java uses it to make two elevator
 * objects, and each one has its own height and target.
 *
 * <p>In a WPILib robot this would be a subsystem: private fields for its motors and sensors,
 * public methods to control it, and a periodic() that runs every loop.
 */
public class Elevator {
  // Fields: variables that belong to each object. private means only code in this file can touch
  // them; everyone else has to go through the methods below.
  private final String name;
  private final double maxHeight;
  private double height = 0.0;
  private double target = 0.0;

  // static: one value shared by the whole class, not one per object.
  // TRY IT: make kMaxStepMeters a field set by the constructor instead, so each elevator can have
  // its own speed.
  private static final double kMaxStepMeters = 0.05;

  /**
   * The constructor runs once, when {@code new Elevator(...)} makes an object. Its job is to give
   * the fields their starting values. {@code this.name} is the field; plain {@code name} is the
   * parameter.
   */
  public Elevator(String name, double maxHeightMeters) {
    this.name = name;
    this.maxHeight = maxHeightMeters;
  }

  /** Where to go. Asking for more than the elevator can reach just goes to the top. */
  public void setTarget(double meters) {
    // This is why the fields are private: every request goes through here, so target can never be
    // below 0 or above maxHeight, whoever asks.
    target = Math.max(0.0, Math.min(meters, maxHeight));
  }

  /** Called every loop: move toward the target, at most 5 cm at a time. */
  public void periodic() {
    // Each call moves only one small step, so the elevator moves over many loops instead of
    // jumping. The step is target - height, kept between -kMaxStepMeters and +kMaxStepMeters.
    double step = Math.max(-kMaxStepMeters, Math.min(target - height, kMaxStepMeters));
    height += step;
  }

  // A getter: other code can read height through this method, but can't change it.
  public double getHeight() {
    return height;
  }

  // TRY IT: add an isAtTop() method below this one, and call it from Main.
  public boolean atTarget() {
    // Decimals rarely land exactly on a value, so "at the target" means within 1 mm.
    return Math.abs(target - height) < 0.001;
  }

  /** Java calls this when you print the object. %.2f means a number with two decimal places. */
  @Override
  public String toString() {
    return String.format("%s elevator at %.2f m", name, height);
  }
}
