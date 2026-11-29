// Pitstop training lesson: Java Basics 1: Variables and Math
// Owner: Pitstop | Author: jvaughn818

/**
 * Lesson 1: variables and math. Click Run (the triangle at the top right) and compare what's
 * printed with the code below. Then change things and run it again.
 *
 * <p>Read this file first. It shows each idea once; Exercises.java then asks you to use them.
 */
public class Main {
  // Java starts every program here, at main, and runs the lines inside from top to bottom.
  public static void main(String[] args) {
    // A variable is a named box that holds one value. Its type says what kind of value fits.
    int teamNumber = 1234; // int: a whole number
    // TRY IT: change batteryVolts to an int. What does the editor say?
    double batteryVolts = 12.6; // double: a number with a decimal point
    boolean enabled = false; // boolean: true or false
    String robotName = "Sparky"; // String: text, in double quotes

    // + joins text and values together. Java works left to right, so as soon as one side is a
    // String, + means "join" rather than "add".
    // TRY IT: print "1" + 2 + 3, then 1 + 2 + "3". Why are they different?
    System.out.println("Team " + teamNumber + " is driving " + robotName);
    System.out.println("Battery: " + batteryVolts + " V");
    System.out.println("Enabled? " + enabled);

    // A variable's value can change. Its type can't.
    // (It prints 11.799999999999999, not 11.8. The README's "Things to try" says why.)
    // TRY IT: add a line that prints 0.1 + 0.2. Is it exactly 0.3?
    batteryVolts = batteryVolts - 0.8;
    enabled = true;
    System.out.println("After the match: " + batteryVolts + " V, enabled? " + enabled);

    // Math works like a calculator: + - * / and parentheses. Robot code does this kind of
    // conversion all the time: how far the robot moves is wheel turns times the circumference.
    double wheelDiameterInches = 4.0;
    double circumferenceInches = Math.PI * wheelDiameterInches;
    System.out.println("One wheel turn moves the robot " + circumferenceInches + " inches");

    // final makes a constant: a value that never changes. FRC code names them kSomething and
    // keeps them together in a file called Constants.java. WPILib does its math in meters, so
    // inches are converted as soon as they come in.
    final double kMetersPerInch = 0.0254;
    double circumferenceMeters = circumferenceInches * kMetersPerInch;
    System.out.println("That's " + circumferenceMeters + " meters");

    // Careful: an int divided by an int is an int. The remainder is thrown away.
    int pieces = 7;
    int robots = 2;
    System.out.println(pieces + " pieces / " + robots + " robots = " + pieces / robots);
    System.out.println("Left over: " + pieces % robots); // % gives the remainder
    System.out.println("As a decimal: " + (double) pieces / robots); // (double) converts first

    // Math has useful helpers. You'll meet Math.abs and Math.max again in every drive command.
    System.out.println("Bigger of 3 and 8: " + Math.max(3, 8));
    System.out.println("Distance from 0 to -2.5: " + Math.abs(-2.5));
    System.out.println("Square root of 2: " + Math.sqrt(2));
  }
}
