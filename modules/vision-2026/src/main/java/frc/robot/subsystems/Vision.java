// Pitstop training lesson: Vision: AprilTags and Pose Estimation (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.subsystems;

import static frc.robot.Constants.Vision.kTrustMetersAt1m;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.vision.SimulatedCamera;
import java.util.Optional;
import java.util.function.Supplier;

/**
 * Turns what the camera sees into pose measurements for the drivetrain.
 *
 * <p>Each loop: ask the camera for a measurement, throw away ones that can't be right, decide how
 * much to trust the rest, and hand them to {@link Drivetrain#addVisionMeasurement}.
 *
 * <p>This is a subsystem with no motors. It is one so the scheduler calls its {@link #periodic()}
 * every loop, and so it sits beside the drivetrain in {@code RobotContainer}. With a real camera,
 * only the line that asks {@link SimulatedCamera} for a result would change.
 */
public class Vision extends SubsystemBase {
  /** Where measurements go: the drivetrain's pose estimator. */
  // An interface with one method, so RobotContainer can pass drivetrain::addVisionMeasurement
  // straight in. Vision never needs to know about the Drivetrain class itself.
  @FunctionalInterface
  public interface MeasurementConsumer {
    void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
  }

  // Where every AprilTag is on the 2026 field. kDefaultField is the current season's layout,
  // loaded from a file inside WPILib. A real camera needs the same layout to work out the pose.
  private final AprilTagFieldLayout field =
      AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
  // TRY IT: add a second, backwards-facing camera: another SimulatedCamera with its own
  // Transform2d (rotated 180 deg), checked in periodic() just like this one.
  private final SimulatedCamera camera = new SimulatedCamera(field);
  private final Supplier<Pose2d> truePose;
  private final MeasurementConsumer consumer;

  // Telemetry for AdvantageScope: the camera's raw estimate, the tags it sees (drawn as the green
  // lines), how many, and whether we used the measurement.
  private final NetworkTable table = NetworkTableInstance.getDefault().getTable("Vision");
  private final StructPublisher<Pose2d> estimatePublisher =
      table.getStructTopic("EstimatedPose", Pose2d.struct).publish();
  private final StructArrayPublisher<Pose3d> tagsPublisher =
      table.getStructArrayTopic("VisibleTags", Pose3d.struct).publish();
  private final IntegerPublisher tagCountPublisher = table.getIntegerTopic("TagCount").publish();
  private final BooleanPublisher acceptedPublisher = table.getBooleanTopic("Accepted").publish();

  /**
   * @param truePose where the simulated robot really is (only the simulated camera may use this)
   * @param consumer where accepted measurements go
   */
  public Vision(Supplier<Pose2d> truePose, MeasurementConsumer consumer) {
    this.truePose = truePose;
    this.consumer = consumer;
  }

  /** Runs every loop: check the camera and pass on anything worth using. */
  @Override
  public void periodic() {
    Optional<SimulatedCamera.Measurement> result = camera.update(truePose.get());
    if (result.isEmpty()) {
      // No tags in view. Clear the green lines, and leave the pose estimator on odometry alone.
      tagsPublisher.set(new Pose3d[0]);
      tagCountPublisher.set(0);
      acceptedPublisher.set(false);
      return;
    }
    SimulatedCamera.Measurement measurement = result.get();
    estimatePublisher.set(measurement.robotPose());
    tagsPublisher.set(measurement.tags().toArray(new Pose3d[0]));
    tagCountPublisher.set(measurement.tags().size());

    boolean accepted = isPlausible(measurement);
    acceptedPublisher.set(accepted);
    if (accepted) {
      // Pass the time the picture was taken, not the time now, so the estimator can compare the
      // measurement with where odometry said the robot was at that moment.
      // TRY IT: pass Timer.getFPGATimestamp() (now) instead of measurement.timestampSeconds(),
      // then drive fast past the hub and watch the estimate trail the cyan ghost. (You'll need
      // import edu.wpi.first.wpilibj.Timer; at the top.)
      consumer.accept(measurement.robotPose(), measurement.timestampSeconds(), trust(measurement));
    }
  }

  /** Throw away measurements that can't be right. A bad one pulls the pose estimate off. */
  private boolean isPlausible(SimulatedCamera.Measurement measurement) {
    Pose2d pose = measurement.robotPose();
    // The robot can't be outside the field.
    // TRY IT: also reject measurements where measurement.averageDistanceMeters() is over 3 m.
    return pose.getX() >= 0.0
        && pose.getX() <= field.getFieldLength()
        && pose.getY() >= 0.0
        && pose.getY() <= field.getFieldWidth();
  }

  /**
   * How much to trust a measurement, as standard deviations for x, y (meters) and heading
   * (radians): the error we expect. Bigger means "trust it less".
   */
  private Matrix<N3, N1> trust(SimulatedCamera.Measurement measurement) {
    // The same shape as the camera's real error: worse with distance squared, better with more
    // tags. We divide by the tag count (not its square root) to lean a little harder on
    // multi-tag measurements, which are much less likely to be badly wrong.
    double distance = measurement.averageDistanceMeters();
    double xy = kTrustMetersAt1m * distance * distance / measurement.tags().size();
    // The gyro knows the heading far better than a camera does, so all but ignore vision's.
    // VecBuilder.fill(x, y, heading) builds the 3-by-1 column the estimator expects. A million
    // radians of expected error means "ignore the heading part completely".
    return VecBuilder.fill(xy, xy, 1e6);
  }
}
