// Pitstop training lesson: Java Basics 2: Decisions and Loops
// Owner: Pitstop | Author: jvaughn818

/**
 * Lesson 2: decisions and loops. Click Run and compare the output with the code. Then change the
 * numbers at the top of each section and run it again.
 *
 * <p>Read this file first: each section shows one idea. Exercises.java then asks you to use them.
 */
public class Main {
  public static void main(String[] args) {
    // --- if / else if / else: run different code depending on a condition. ---
    // Java checks the conditions in order and runs only the first block that's true, so the
    // order matters: 12.5 volts is also >= 11.0, but it never reaches that check.
    double batteryVolts = 11.6;
    if (batteryVolts >= 12.0) {
      System.out.println("Battery is good");
    } else if (batteryVolts >= 11.0) {
      System.out.println("Battery is low, swap it after this match");
    } else {
      System.out.println("Battery is too low to play");
    }

    // Comparisons give a boolean: == != < <= > >=
    // Combine them with && (and), || (or) and ! (not). Robot code asks questions like this
    // constantly: only run the intake when the robot is enabled and isn't already holding a piece.
    boolean enabled = true;
    boolean hasPiece = false;
    if (enabled && !hasPiece) {
      System.out.println("Run the intake");
    }

    // --- while: repeat as long as a condition is true. ---
    // Robot code runs in a loop every 20 milliseconds. Here an elevator moves 0.1 m each time
    // around until it reaches its target. The condition is checked before each time around, and
    // height changes inside the loop, so it's sure to stop.
    double height = 0.0;
    // TRY IT: change target to 0.3. Why does it print 0.30000000000000004?
    double target = 0.45;
    int loops = 0;
    while (height < target) {
      height = height + 0.1;
      loops++; // loops++ is short for loops = loops + 1
    }
    System.out.println("Reached " + height + " m after " + loops + " loops");

    // --- for: repeat a counted number of times. ---
    // Start at 1; keep going while second <= 3; add 1 each time around.
    // TRY IT: write a loop below this one that counts down from 10 to 1 and then prints "Go!".
    for (int second = 1; second <= 3; second++) {
      System.out.println("Auto: " + second + " s");
    }

    // --- Arrays: one variable holding a list of values. ---
    // A swerve drive has four modules, so robot code keeps their speeds in an array. The size is
    // fixed when the array is made: this one always holds exactly four values.
    double[] moduleSpeeds = {1.5, -3.0, 2.0, 0.5};
    System.out.println("There are " + moduleSpeeds.length + " modules");
    // TRY IT: print moduleSpeeds[4]. Read the error: which line does Java say went wrong?
    System.out.println("The first is going " + moduleSpeeds[0] + " m/s"); // counting starts at 0

    // A for-each loop visits every value in turn.
    double total = 0.0;
    for (double speed : moduleSpeeds) {
      total += speed; // total += speed is short for total = total + speed
    }
    System.out.println("Total: " + total);

    // Or count with an index when you need to know which one you're on. i goes 0, 1, 2, 3 and
    // stops before moduleSpeeds.length (4), because 4 is one past the last index.
    for (int i = 0; i < moduleSpeeds.length; i++) {
      if (moduleSpeeds[i] < 0) {
        System.out.println("Module " + i + " is going backwards");
      }
    }
  }
}
