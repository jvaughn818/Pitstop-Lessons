// Pitstop training lesson: PathPlanner Autos (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

import static first.robot.Constants.Field.kPickupPose;
import static first.robot.Constants.Field.kReachMeters;
import static first.robot.Constants.Field.kScoringPose;

import org.wpilib.math.geometry.Pose2d;
// Changed in 2027: Telemetry.log() replaces the NetworkTables publishers (IntegerPublisher,
// StringPublisher, StructPublisher) 2026 set up by hand. Pose2d is in org.wpilib.math.geometry.
import org.wpilib.telemetry.Telemetry;

/**
 * The simulated game: a loading station where the robot picks up pieces, a goal where it scores
 * them, and the score.
 *
 * <p>A real robot doesn't need this class. It is what turns the simulation into a small match.
 * AdvantageScope draws the two spots on the field as arrows pointing the way the robot should
 * face. {@link RobotContainer} asks it where the robot is, and tells it each time a piece is let
 * go.
 */
public class GameField {
  private int score = 0;
  private int misses = 0;

  // Changed in 2027: kept in a plain field and logged every loop (was a StringPublisher set
  // once in the constructor and again after each shot).
  private String lastShot = "none yet";

  /** Whether the robot is close enough to the loading station to pick up a piece. */
  public boolean atPickup(Pose2d robot) {
    // Straight-line distance between the two points, in meters. Which way it faces doesn't matter.
    return robot.getTranslation().getDistance(kPickupPose.getTranslation()) < kReachMeters;
  }

  /** Whether the robot is close enough to the goal to score. */
  public boolean atGoal(Pose2d robot) {
    return robot.getTranslation().getDistance(kScoringPose.getTranslation()) < kReachMeters;
  }

  /** Count a piece the robot let go of: a point if {@code scored}, otherwise a miss. */
  public void recordShot(boolean scored) {
    if (scored) {
      score++;
    } else {
      misses++;
    }
    lastShot = scored ? "scored" : "missed";
  }

  /** Called every loop by {@link RobotContainer}. */
  public void update() {
    // Logged every loop, so moving kScoringPose in Constants moves the arrow too. Everything goes
    // under /Telemetry/Field/, where AdvantageScope's tabs read it. Pose2d.struct sends a pose as
    // typed data, so AdvantageScope knows to draw it on the field.
    // Changed in 2027: Telemetry.log("Field/...", value) (was a publisher field per topic).
    Telemetry.log("Field/Pickup", kPickupPose, Pose2d.struct);
    Telemetry.log("Field/Goal", kScoringPose, Pose2d.struct);
    Telemetry.log("Field/Score", score);
    Telemetry.log("Field/Misses", misses);
    Telemetry.log("Field/LastShot", lastShot);
  }
}
