// Pitstop training lesson: PathPlanner Autos (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot;

import static frc.robot.Constants.Field.kPickupPose;
import static frc.robot.Constants.Field.kReachMeters;
import static frc.robot.Constants.Field.kScoringPose;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StructPublisher;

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

  // Everything goes under /Field/ in NetworkTables, where AdvantageScope's tabs read it. Pose2d is
  // sent as a struct (typed binary data) so AdvantageScope knows to draw it on the field.
  private final NetworkTable table = NetworkTableInstance.getDefault().getTable("Field");
  private final StructPublisher<Pose2d> pickupPublisher =
      table.getStructTopic("Pickup", Pose2d.struct).publish();
  private final StructPublisher<Pose2d> goalPublisher =
      table.getStructTopic("Goal", Pose2d.struct).publish();
  private final IntegerPublisher scorePublisher = table.getIntegerTopic("Score").publish();
  private final IntegerPublisher missesPublisher = table.getIntegerTopic("Misses").publish();
  private final StringPublisher lastShotPublisher = table.getStringTopic("LastShot").publish();

  public GameField() {
    lastShotPublisher.set("none yet");
  }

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
    lastShotPublisher.set(scored ? "scored" : "missed");
  }

  /** Called every loop by {@link RobotContainer}. */
  public void update() {
    // Published every loop, so moving kScoringPose in Constants moves the arrow too.
    pickupPublisher.set(kPickupPose);
    goalPublisher.set(kScoringPose);
    scorePublisher.set(score);
    missesPublisher.set(misses);
  }
}
