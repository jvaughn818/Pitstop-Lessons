// Pitstop training lesson: Vision: AprilTags and Pose Estimation (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.vision;

import static frc.robot.Constants.Vision.kHorizontalFovDegrees;
import static frc.robot.Constants.Vision.kLatencySeconds;
import static frc.robot.Constants.Vision.kMaxRangeMeters;
import static frc.robot.Constants.Vision.kMaxViewAngleDegrees;
import static frc.robot.Constants.Vision.kNoiseMetersAt1m;
import static frc.robot.Constants.Vision.kRobotToCamera;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.wpilibj.Timer;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Random;

/**
 * Pretends to be an AprilTag camera such as a Limelight or a PhotonVision coprocessor.
 *
 * <p>A real camera finds the tags in its picture and, because it knows where every tag is on the
 * field, works out where the robot must be. This one cheats: the simulator knows where the robot
 * really is, so it checks which tags the camera could see from there, and reports that position
 * with the kind of error a real camera has. Its answers are what the robot code gets from a real
 * camera: a pose, the time the picture was taken, and which tags were used.
 *
 * <p>Only {@link frc.robot.subsystems.Vision} uses this class. On a real robot you would delete it
 * and read the camera's results from NetworkTables or the vendor's library instead.
 */
public class SimulatedCamera {
  /** What the camera reports for one picture. */
  // A record is a small class that just holds values; Java writes the getters for you
  // (measurement.robotPose(), measurement.timestampSeconds(), ...).
  public record Measurement(
      Pose2d robotPose, double timestampSeconds, List<Pose3d> tags, double averageDistanceMeters) {}

  // Where every AprilTag is on the field: its ID, position and the way its printed side faces.
  private final AprilTagFieldLayout field;
  private final Random random = new Random();

  // Where the robot really was over the last second, so the camera can report a picture taken
  // kLatencySeconds ago, like a real one.
  private final TimeInterpolatableBuffer<Pose2d> history =
      TimeInterpolatableBuffer.createBuffer(1.0);

  // TRY IT: for a second, backwards-facing camera, take a Transform2d here and use it in place
  // of kRobotToCamera.
  public SimulatedCamera(AprilTagFieldLayout field) {
    this.field = field;
  }

  /**
   * Call every loop with where the robot really is.
   *
   * @return what the camera saw, or nothing if it couldn't see any tags
   */
  public Optional<Measurement> update(Pose2d truePose) {
    // Seconds since the robot program started. Every timestamp in this project uses this clock.
    double now = Timer.getFPGATimestamp();
    history.addSample(now, truePose);

    // The picture was taken a little while ago, when the robot was somewhere slightly different.
    // getSample() looks that moment up in the history, blending the two nearest samples.
    double pictureTime = now - kLatencySeconds;
    Optional<Pose2d> robotThen = history.getSample(pictureTime);
    if (robotThen.isEmpty()) {
      return Optional.empty();
    }
    // The camera is not at the robot's center: move 0.3 m forward along the way the robot faces.
    Pose2d cameraPose = robotThen.get().transformBy(kRobotToCamera);

    List<Pose3d> seen = new ArrayList<>();
    double totalDistance = 0.0;
    // Tags are placed in 3D (some are high on the wall), but this robot lives on a flat floor,
    // so each check uses the tag's position seen from above (toPose2d()).
    for (AprilTag tag : field.getTags()) {
      Pose2d tagPose = tag.pose.toPose2d();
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
      double bearing = cameraToTag.getAngle().minus(cameraPose.getRotation()).getDegrees();
      if (Math.abs(bearing) > kHorizontalFovDegrees / 2) {
        continue;
      }
      // Seen from behind or too edge-on. A tag's rotation is the way its printed side faces.
      // unaryMinus() flips the arrow so it points from the tag back to the camera; if that
      // matches the way the tag faces (0 deg), the camera is looking straight at its face.
      double viewAngle =
          cameraToTag.unaryMinus().getAngle().minus(tagPose.getRotation()).getDegrees();
      if (Math.abs(viewAngle) > kMaxViewAngleDegrees) {
        continue;
      }

      seen.add(tag.pose);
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
    double error = kNoiseMetersAt1m * averageDistance * averageDistance / Math.sqrt(seen.size());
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
}
