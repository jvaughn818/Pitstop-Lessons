// Pitstop training lesson: Vision: Two Cameras (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.vision;

import static first.robot.Constants.Vision.kHorizontalFovDegrees;
import static first.robot.Constants.Vision.kLatencySeconds;
import static first.robot.Constants.Vision.kMaxRangeMeters;
import static first.robot.Constants.Vision.kMaxViewAngleDegrees;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Random;
// Changed in 2027: Field and FieldTag from org.wpilib.fields (were AprilTagFieldLayout and
// AprilTag from edu.wpi.first.apriltag).
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
// Changed in 2027: math classes are in org.wpilib.math.* (was edu.wpi.first.math.*).
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
// Changed in 2027: Timer is in org.wpilib.system (was edu.wpi.first.wpilibj).
import org.wpilib.system.Timer;

/**
 * Pretends to be an AprilTag camera such as a Limelight or a PhotonVision coprocessor.
 *
 * <p>A real camera finds the tags in its picture and, because it knows where every tag is on the
 * field, works out where the robot must be. This one cheats: the simulator knows where the robot
 * really is, so it checks which tags the camera could see from there, and reports that position
 * with the kind of error a real camera has. Its answers are what the robot code gets from a real
 * camera: a pose, the time the picture was taken, and which tags were used.
 *
 * <p>Each camera is its own object with its own place on the robot and its own quality, so the
 * robot can have as many as you like: {@link first.robot.subsystems.Vision} makes two.
 *
 * <p>Only {@link first.robot.subsystems.Vision} uses this class. On a real robot you would delete
 * it and read the camera's results from NetworkTables or the vendor's library instead.
 */
public class SimulatedCamera {
  /** What the camera reports for one picture. */
  // A record is a small class that just holds values; Java writes the getters for you
  // (measurement.robotPose(), measurement.timestampSeconds(), ...).
  public record Measurement(
      Pose2d robotPose, double timestampSeconds, List<Pose3d> tags, double averageDistanceMeters) {}

  // Where every AprilTag is on the field: its ID, position and the way its printed side faces.
  // Changed in 2027: a Field (was an AprilTagFieldLayout).
  private final Field field;
  // Where this camera sits on the robot, and how much error it has at 1 m.
  private final Transform2d robotToCamera;
  private final double noiseMetersAt1m;
  private final Random random = new Random();

  // Where the robot really was over the last second, so the camera can report a picture taken
  // kLatencySeconds ago, like a real one.
  private final TimeInterpolatableBuffer<Pose2d> history =
      TimeInterpolatableBuffer.createBuffer(1.0);

  /**
   * @param field where every tag is
   * @param robotToCamera where the camera sits on the robot, from the robot's center
   * @param noiseMetersAt1m the camera's real error for a tag 1 m away
   */
  // Changed in 2027: takes a Field (was an AprilTagFieldLayout).
  public SimulatedCamera(Field field, Transform2d robotToCamera, double noiseMetersAt1m) {
    this.field = field;
    this.robotToCamera = robotToCamera;
    this.noiseMetersAt1m = noiseMetersAt1m;
  }

  /**
   * Call every loop with where the robot really is.
   *
   * @return what the camera saw, or nothing if it couldn't see any tags
   */
  public Optional<Measurement> update(Pose2d truePose) {
    // Seconds since the robot program started. Every timestamp in this project uses this clock.
    // Changed in 2027: Timer.getTimestamp() (was Timer.getFPGATimestamp()).
    double now = Timer.getTimestamp();
    history.addSample(now, truePose);

    // The picture was taken a little while ago, when the robot was somewhere slightly different.
    // getSample() looks that moment up in the history, blending the two nearest samples.
    double pictureTime = now - kLatencySeconds;
    Optional<Pose2d> robotThen = history.getSample(pictureTime);
    if (robotThen.isEmpty()) {
      return Optional.empty();
    }
    // The camera is not at the robot's center. transformBy() moves along the robot's own axes
    // (forward, left) and adds the camera's turn: for the back camera, 0.3 m backward and facing
    // the opposite way to the robot.
    Pose2d cameraPose = robotThen.get().transformBy(robotToCamera);

    List<Pose3d> seen = new ArrayList<>();
    double totalDistance = 0.0;
    // Tags are placed in 3D (some are high on the wall), but this robot lives on a flat floor,
    // so each check uses the tag's position seen from above (toPose2d()).
    // Changed in 2027: FieldTag and tag.getPose() (were AprilTag and the tag.pose field).
    for (FieldTag tag : field.getTags()) {
      Pose2d tagPose = tag.getPose().toPose2d();
      // An arrow from the camera to the tag; its length is the distance in meters.
      Translation2d cameraToTag = tagPose.getTranslation().minus(cameraPose.getTranslation());
      double distance = cameraToTag.getNorm();

      // Too far away to read.
      if (distance > kMaxRangeMeters) {
        continue;
      }
      // Outside the picture: too far left or right of where the camera points.
      // The bearing is the angle between "where the camera points" and "where the tag is":
      // 0 deg is dead ahead, positive is to the left.
      // Changed in 2027: directionOf(cameraToTag) (was cameraToTag.getAngle(), which now returns
      // an Optional).
      double bearing = directionOf(cameraToTag).minus(cameraPose.getRotation()).getDegrees();
      if (Math.abs(bearing) > kHorizontalFovDegrees / 2) {
        continue;
      }
      // Seen from behind or too edge-on. A tag's rotation is the way its printed side faces.
      // unaryMinus() flips the arrow so it points from the tag back to the camera; if that
      // matches the way the tag faces (0 deg), the camera is looking straight at its face.
      // Changed in 2027: directionOf(...) (was .getAngle()).
      double viewAngle =
          directionOf(cameraToTag.unaryMinus()).minus(tagPose.getRotation()).getDegrees();
      if (Math.abs(viewAngle) > kMaxViewAngleDegrees) {
        continue;
      }

      // Changed in 2027: tag.getPose() (was the tag.pose field).
      seen.add(tag.getPose());
      totalDistance += distance;
    }

    if (seen.isEmpty()) {
      return Optional.empty();
    }

    // Real cameras get worse fast with distance (a far tag is only a few pixels wide), and better
    // with more tags in view.
    // Error grows with distance squared: twice as far is four times the error. Dividing by the
    // square root of the tag count is what averaging several independent readings does.
    double averageDistance = totalDistance / seen.size();
    double error = noiseMetersAt1m * averageDistance * averageDistance / Math.sqrt(seen.size());
    // nextGaussian() is random noise with a standard deviation of 1, so multiplying by `error`
    // gives noise with a standard deviation of `error` meters. The heading gets 20 deg of noise
    // per meter of position error: cameras are poor at heading.
    Pose2d measured =
        new Pose2d(
            robotThen.get().getX() + random.nextGaussian() * error,
            robotThen.get().getY() + random.nextGaussian() * error,
            robotThen
                .get()
                .getRotation()
                .plus(Rotation2d.fromDegrees(random.nextGaussian() * error * 20.0)));

    // Report when the picture was taken, not now: that is what a real camera does too.
    return Optional.of(new Measurement(measured, pictureTime, seen, averageDistance));
  }

  /** The direction an arrow points, measured counterclockwise from the +x axis. */
  // Changed in 2027: new helper. Translation2d.getAngle() returns an Optional<Rotation2d> (was a
  // plain Rotation2d), because an arrow with no length has no direction. atan2(y, x) gives the
  // angle directly; the camera and a tag are never in exactly the same spot.
  private static Rotation2d directionOf(Translation2d arrow) {
    return Rotation2d.fromRadians(Math.atan2(arrow.getY(), arrow.getX()));
  }
}
