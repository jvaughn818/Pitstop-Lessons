// Pitstop training lesson: Java Basics 5: Lambdas
// Owner: Pitstop | Author: jvaughn818

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.DoubleUnaryOperator;

/**
 * Lesson 5 exercises. Each method gives back a lambda (or runs one). The TODO lines already return
 * a lambda so the file runs, but it's the wrong one. Click Run in this file to check.
 *
 * <p>Read it after Main.java. Check.java does the checking.
 *
 * <p>Methods that take and return lambdas are how robot code builds up joystick inputs: a drive
 * command gets a supplier that's already been inverted and deadbanded, one step at a time.
 */
public class Exercises {

  /** 1. A lambda that multiplies its input by {@code factor}. scaleBy(3) turns 2 into 6. */
  static DoubleUnaryOperator scaleBy(double factor) {
    return x -> -1.0; // TODO
  }

  /**
   * 2. Pushing a joystick forward reads as negative, so robot code flips it. Return a supplier that
   * gives the negative of whatever {@code input} gives, read fresh every time it's asked.
   */
  static DoubleSupplier inverted(DoubleSupplier input) {
    return () -> -1.0; // TODO
  }

  /** 3. A supplier that gives {@code input}'s value, but 0 when it's closer to 0 than band. */
  static DoubleSupplier withDeadband(DoubleSupplier input, double band) {
    return () -> -1.0; // TODO
  }

  /** 4. A condition that's true only when both {@code a} and {@code b} are true. */
  static BooleanSupplier both(BooleanSupplier a, BooleanSupplier b) {
    return () -> false; // TODO
  }

  /** 5. Run {@code action} {@code times} times. */
  static void repeat(Runnable action, int times) {
    // TODO
  }

  /** 6. A condition that's true whenever {@code stick} is pushed forward past {@code limit}. */
  static BooleanSupplier pushedPast(Joystick stick, double limit) {
    return () -> false; // TODO
  }

  // ---------------------------------------------------------------------------------------------
  // The checks. You don't need to change anything below this line.
  // stick::getY hands your methods a supplier that reads the stick. The checks then move the
  // stick and ask again, to see whether your lambda notices.

  public static void main(String[] args) {
    Check.near("1. scaleBy(3) turns 2 into 6", scaleBy(3).applyAsDouble(2), 6.0);
    Check.near("1. scaleBy(0.5) turns -4 into -2", scaleBy(0.5).applyAsDouble(-4), -2.0);

    Joystick stick = new Joystick();
    DoubleSupplier flipped = inverted(stick::getY);
    stick.setY(0.4);
    Check.near("2. inverted at 0.4 is -0.4", flipped.getAsDouble(), -0.4);
    stick.setY(-0.7);
    Check.near("2. then at -0.7 it's 0.7 (read fresh)", flipped.getAsDouble(), 0.7);

    DoubleSupplier deadbanded = withDeadband(stick::getY, 0.1);
    stick.setY(0.05);
    Check.near("3. withDeadband at 0.05 is 0", deadbanded.getAsDouble(), 0.0);
    stick.setY(-0.6);
    Check.near("3. withDeadband at -0.6 is -0.6", deadbanded.getAsDouble(), -0.6);

    Check.equal("4. both(true, true)", both(() -> true, () -> true).getAsBoolean(), true);
    Check.equal("4. both(true, false)", both(() -> true, () -> false).getAsBoolean(), false);

    int[] count = {0}; // an array, so the lambda can change what's inside it
    repeat(() -> count[0]++, 3);
    Check.equal("5. repeat 3 times runs it 3 times", count[0], 3);
    repeat(() -> count[0]++, 0);
    Check.equal("5. repeat 0 times runs it no times", count[0], 3);

    BooleanSupplier pastHalf = pushedPast(stick, 0.5);
    stick.setY(0.8);
    Check.equal("6. pushedPast(0.5) at 0.8", pastHalf.getAsBoolean(), true);
    stick.setY(0.2);
    Check.equal("6. then at 0.2 (read fresh)", pastHalf.getAsBoolean(), false);
    Check.summary();
  }
}
