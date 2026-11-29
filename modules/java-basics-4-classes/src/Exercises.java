// Pitstop training lesson: Java Basics 4: Classes and Objects
// Owner: Pitstop | Author: jvaughn818

import java.util.ArrayList;

/**
 * Lesson 4 exercises. Exercises 1 and 2 are in Intake.java and MatchClock.java. Exercise 3 is
 * below. Click Run in this file to check all three.
 *
 * <p>Read Main.java and Elevator.java first. Check.java does the checking.
 */
public class Exercises {

  // Exercise 3 works on a list of objects, the way robot code sometimes loops over several
  // mechanisms of the same kind. Each Intake in the list is a separate object with its own fields.
  /**
   * 3. Tell every intake in the list to score. Return how many of them actually scored (the ones
   * that were holding a piece).
   */
  static int scoreAll(ArrayList<Intake> intakes) {
    return -1; // TODO
  }

  // ---------------------------------------------------------------------------------------------
  // The checks. You don't need to change anything below this line.
  // They run in order, like a story: each check depends on what the ones before it did to the
  // same object, so fix the first failure first.

  public static void main(String[] args) {
    Intake intake = new Intake();
    Check.equal("1. a new intake isn't holding a piece", intake.hasPiece(), false);
    Check.equal("1. pickUp() works when empty", intake.pickUp(), true);
    Check.equal("1. then hasPiece() is true", intake.hasPiece(), true);
    Check.equal("1. pickUp() fails when already holding one", intake.pickUp(), false);
    Check.equal("1. score() works when holding a piece", intake.score(), true);
    Check.equal("1. then hasPiece() is false", intake.hasPiece(), false);
    Check.equal("1. score() fails when empty", intake.score(), false);
    intake.pickUp();
    intake.score();
    Check.equal("1. after scoring twice, getScored() is 2", intake.getScored(), 2);
    Check.equal("1. a new intake has its own count", new Intake().getScored(), 0);

    MatchClock clock = new MatchClock(150);
    Check.near("2. a 150 s match starts with 150 s left", clock.remaining(), 150);
    Check.equal("2. it starts in auto", clock.phase(), "auto");
    clock.advance(10);
    Check.near("2. after 10 s, 140 s are left", clock.remaining(), 140);
    Check.equal("2. after 10 s it's still auto", clock.phase(), "auto");
    clock.advance(5);
    Check.equal("2. after 15 s it's teleop", clock.phase(), "teleop");
    Check.equal("2. after 15 s it isn't over", clock.isOver(), false);
    clock.advance(500);
    Check.near("2. remaining() never goes below 0", clock.remaining(), 0);
    Check.equal("2. then isOver() is true", clock.isOver(), true);
    Check.equal("2. then the phase is over", clock.phase(), "over");
    MatchClock practice = new MatchClock(30);
    practice.advance(20);
    Check.near("2. a separate 30 s clock has 10 s left after 20", practice.remaining(), 10);

    ArrayList<Intake> intakes = new ArrayList<>();
    for (int i = 0; i < 4; i++) {
      intakes.add(new Intake());
    }
    intakes.get(0).pickUp();
    intakes.get(2).pickUp();
    Check.equal("3. scoreAll with 2 of 4 holding pieces is 2", scoreAll(intakes), 2);
    Check.equal("3. and then none are holding pieces", scoreAll(intakes), 0);
    Check.summary();
  }
}
