// Pitstop training lesson: Vision: AprilTags and Pose Estimation (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Vision.kTrustMetersAt1m;

import first.robot.vision.SimulatedCamera;
import java.util.Optional;
import java.util.function.Supplier;
// Changed in 2027: SubsystemBase is in org.wpilib.command2 (was edu.wpi.first.wpilibj2.command).
import org.wpilib.command2.SubsystemBase;
// Changed in 2027: Field and Fields from org.wpilib.fields (were AprilTagFieldLayout and
// AprilTagFields from edu.wpi.first.apriltag).
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
// Changed in 2027: Matrix and VecBuilder are in org.wpilib.math.linalg (were in
// edu.wpi.first.math).
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
// Changed in 2027: Telemetry replaces the NetworkTables publishers.
import org.wpilib.telemetry.Telemetry;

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

  // Where every AprilTag is on the 2026 field.
  // The layout is loaded from a file inside WPILib. A real camera needs the same layout to work
  // out the pose.
  // Changed in 2027: Field.loadField(Fields.FRC_2026_REBUILT_WELDED) (was
  // AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField)).
  private final Field field = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
  // TRY IT: add a second, backwards-facing camera: another SimulatedCamera with its own
  // Transform2d (rotated 180 deg), checked in periodic() just like this one.
  private final SimulatedCamera camera = new SimulatedCamera(field);
  private final Supplier<Pose2d> truePose;
  private final MeasurementConsumer consumer;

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
    // Telemetry for AdvantageScope: the camera's raw estimate, the tags it sees (drawn as the
    // green lines), how many, and whether we used the measurement.
    // Changed in 2027: Telemetry.log("Vision/...", value) every loop (was a NetworkTable with one
    // publisher per value). It appears under /Telemetry/ in NetworkTables.
    Optional<SimulatedCamera.Measurement> result = camera.update(truePose.get());
    if (result.isEmpty()) {
      // No tags in view. Clear the green lines, and leave the pose estimator on odometry alone.
      Telemetry.log("Vision/VisibleTags", new Pose3d[0], Pose3d.struct);
      Telemetry.log("Vision/TagCount", 0);
      Telemetry.log("Vision/Accepted", false);
      return;
    }
    SimulatedCamera.Measurement measurement = result.get();
    Telemetry.log("Vision/EstimatedPose", measurement.robotPose(), Pose2d.struct);
    Telemetry.log("Vision/VisibleTags", measurement.tags().toArray(new Pose3d[0]), Pose3d.struct);
    Telemetry.log("Vision/TagCount", measurement.tags().size());

    boolean accepted = isPlausible(measurement);
    Telemetry.log("Vision/Accepted", accepted);
    if (accepted) {
      // Pass the time the picture was taken, not the time now, so the estimator can compare the
      // measurement with where odometry said the robot was at that moment.
      // TRY IT: pass Timer.getTimestamp() (now) instead of measurement.timestampSeconds(), then
      // drive fast past the hub and watch the estimate trail the cyan ghost. (You'll need
      // import org.wpilib.system.Timer; at the top.)
      consumer.accept(measurement.robotPose(), measurement.timestampSeconds(), trust(measurement));
    }
  }

  /** Throw away measurements that can't be right. A bad one pulls the pose estimate off. */
  private boolean isPlausible(SimulatedCamera.Measurement measurement) {
    Pose2d pose = measurement.robotPose();
    // The robot can't be outside the field.
    // TRY IT: also reject measurements where measurement.averageDistanceMeters() is over 3 m.
    // Changed in 2027: the field's origin is its center, so x runs from -length/2 to +length/2
    // and y from -width/2 to +width/2 (in 2026 both started at 0 in the blue corner).
    return Math.abs(pose.getX()) <= field.getFieldLength() / 2.0
        && Math.abs(pose.getY()) <= field.getFieldWidth() / 2.0;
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
