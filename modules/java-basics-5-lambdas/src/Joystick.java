// Pitstop training lesson: Java Basics 5: Lambdas
// Owner: Pitstop | Author: jvaughn818

/**
 * A pretend joystick. In a real robot the driver moves it; here, code calls setY.
 *
 * <p>Main.java and Exercises.java use it to show the difference between reading the stick once and
 * reading it every time.
 */
public class Joystick {
  private double y = 0.0;

  /** How far the stick is pushed: -1 is all the way back, 1 is all the way forward. */
  public double getY() {
    return y;
  }

  public void setY(double y) {
    this.y = y;
  }
}
