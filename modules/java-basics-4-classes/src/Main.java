// Pitstop training lesson: Java Basics 4: Classes and Objects
// Owner: Pitstop | Author: jvaughn818

import java.util.ArrayList;

/**
 * Lesson 4: classes and objects. Open Elevator.java alongside this file, then click Run here.
 *
 * <p>Main is the code that uses the Elevator class: it makes elevator objects and tells them what
 * to do. In a robot, RobotContainer plays this part, making one of each subsystem with new.
 */
public class Main {
  public static void main(String[] args) {
    // new makes an object from a class, and runs its constructor.
    Elevator left = new Elevator("Left", 1.2);
    Elevator right = new Elevator("Right", 0.8);

    // Call a method on a particular object with a dot. Each object has its own fields, so
    // left and right don't affect each other.
    left.setTarget(1.0);
    right.setTarget(1.0); // the right one only reaches 0.8

    // A pretend robot loop: call each elevator's periodic() until both have arrived. In a real
    // robot, WPILib calls every subsystem's periodic() for you, every 20 milliseconds.
    int loops = 0;
    while (!left.atTarget() || !right.atTarget()) {
      left.periodic();
      right.periodic();
      loops++;
    }
    System.out.println("After " + loops + " loops:");
    System.out.println(left); // println calls toString()
    System.out.println(right);

    // The fields are private, so this line wouldn't compile. Remove the // and see what the
    // editor says:
    // left.height = 5.0;

    // An ArrayList is a list that can grow, unlike an array. <Elevator> says what it holds.
    // The import at the top of the file tells Java where to find ArrayList.
    ArrayList<Elevator> elevators = new ArrayList<>();
    elevators.add(left);
    elevators.add(right);
    elevators.add(new Elevator("Spare", 2.0));
    System.out.println();
    System.out.println("There are " + elevators.size() + " elevators. Sending them all to 0.5 m:");
    for (Elevator elevator : elevators) {
      elevator.setTarget(0.5);
      for (int i = 0; i < 100; i++) {
        elevator.periodic();
      }
      System.out.println(elevator);
    }

    // TRY IT: make a MatchClock here (once Exercise 2 passes), and print its phase every 5
    // seconds of a match.
  }
}
