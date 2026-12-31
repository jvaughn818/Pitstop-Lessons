// Pitstop training lesson: Vision: Two Cameras (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Vision.kBackNoiseMetersAt1m;
import static first.robot.Constants.Vision.kBackTrustMetersAt1m;
import static first.robot.Constants.Vision.kFrontNoiseMetersAt1m;
import static first.robot.Constants.Vision.kFrontTrustMetersAt1m;
import static first.robot.Constants.Vision.kRobotToBackCamera;
import static first.robot.Constants.Vision.kRobotToFrontCamera;

import first.robot.vision.SimulatedCamera;
import java.util.List;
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
 * Turns what two cameras see into pose measurements for the drivetrain.
 *
 * <p>Each loop, for each camera: ask it for a measurement, throw away ones that can't be right,
 * decide how much to trust the rest, and hand them to {@link Drivetrain#addVisionMeasurement}.
 * The cameras never talk to each other. The pose estimator is what combines them: it takes every
 * measurement, from any camera, at the time its picture was taken, weighted by its trust.
 *
 * <p>Why two? One camera only sees the tags it faces. A back camera keeps the estimate corrected
 * while the robot drives away from the tags, and when both see tags the estimate settles faster.
 *
 * <p>This is a subsystem with no motors. It is one so the scheduler calls its {@link #periodic()}
 * every loop, and so it sits beside the drivetrain in {@code RobotContainer}. With real cameras,
 * only the lines that ask {@link SimulatedCamera} for a result would change.
 */
public class Vision extends SubsystemBase {
  /** Where measurements go: the drivetrain's pose estimator. */
  // An interface with one method, so RobotContainer can pass drivetrain::addVisionMeasurement
  // straight in. Vision never needs to know about the Drivetrain class itself.
  @FunctionalInterface
  public interface MeasurementConsumer {
    void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
  }

  /**
   * One camera on the robot.
   *
   * @param name used in the telemetry topics, e.g. /Telemetry/Vision/Front/...
   * @param device the (simulated) camera itself
   * @param trustMetersAt1m how much to trust it: the error we expect for one tag 1 m away
   */
  // A record keeps the three things that belong to one camera together, so periodic() can treat
  // every camera the same way in one loop.
  private record Camera(String name, SimulatedCamera device, double trustMetersAt1m) {}

  // Where every AprilTag is on the 2026 field. Both cameras use the same layout.
  // Changed in 2027: Field.loadField(Fields.FRC_2026_REBUILT_WELDED) (was
  // AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField)).
  private final Field field = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

  // The robot's cameras. Adding a third is one more line here (and its numbers in Constants).
  // TRY IT: delete the "Back" line and drive the "Turn around, then four laps" auto: with only
  // the front camera, the estimate drifts like the orange ghost while the robot faces away.
  private final List<Camera> cameras =
      List.of(
          new Camera(
              "Front",
              new SimulatedCamera(field, kRobotToFrontCamera, kFrontNoiseMetersAt1m),
              kFrontTrustMetersAt1m),
          new Camera(
              "Back",
              new SimulatedCamera(field, kRobotToBackCamera, kBackNoiseMetersAt1m),
              kBackTrustMetersAt1m));

  private final Supplier<Pose2d> truePose;
  private final MeasurementConsumer consumer;

  /**
   * @param truePose where the simulated robot really is (only the simulated cameras may use this)
   * @param consumer where accepted measurements go
   */
  public Vision(Supplier<Pose2d> truePose, MeasurementConsumer consumer) {
    this.truePose = truePose;
    this.consumer = consumer;
  }

  /** Runs every loop: check every camera and pass on anything worth using. */
  @Override
  public void periodic() {
    Pose2d robot = truePose.get();
    int used = 0;
    for (Camera camera : cameras) {
      if (process(camera, robot)) {
        used++;
      }
    }
    // How many cameras corrected the pose this loop: 0, 1 or 2. Graph it while you drive.
    Telemetry.log("Vision/CamerasUsed", used);
  }

  /**
   * Check one camera and, if its measurement is worth using, hand it to the pose estimator.
   *
   * @return whether a measurement from this camera was used
   */
  private boolean process(Camera camera, Pose2d robot) {
    // Each camera logs under its own name, so AdvantageScope can draw them in different colors.
    // Changed in 2027: Telemetry.log("Vision/...", value) every loop (was a NetworkTable with one
    // publisher per value). It appears under /Telemetry/ in NetworkTables.
    String prefix = "Vision/" + camera.name() + "/";
    Optional<SimulatedCamera.Measurement> result = camera.device().update(robot);
    if (result.isEmpty()) {
      // No tags in view. Clear this camera's lines; the other camera may still see some.
      Telemetry.log(prefix + "VisibleTags", new Pose3d[0], Pose3d.struct);
      Telemetry.log(prefix + "TagCount", 0);
      Telemetry.log(prefix + "Accepted", false);
      return false;
    }
    SimulatedCamera.Measurement measurement = result.get();
    Telemetry.log(prefix + "EstimatedPose", measurement.robotPose(), Pose2d.struct);
    Telemetry.log(prefix + "VisibleTags", measurement.tags().toArray(new Pose3d[0]), Pose3d.struct);
    Telemetry.log(prefix + "TagCount", measurement.tags().size());

    boolean accepted = isPlausible(measurement);
    Telemetry.log(prefix + "Accepted", accepted);
    if (accepted) {
      // Each camera's measurement goes in on its own, with the time its picture was taken. Two
      // measurements in one loop are fine: the estimator folds in one, then the other.
      consumer.accept(
          measurement.robotPose(),
          measurement.timestampSeconds(),
          trust(measurement, camera.trustMetersAt1m()));
    }
    return accepted;
  }

  /** Throw away measurements that can't be right. A bad one pulls the pose estimate off. */
  private boolean isPlausible(SimulatedCamera.Measurement measurement) {
    Pose2d pose = measurement.robotPose();
    // The robot can't be outside the field.
    // TRY IT: also reject measurements where measurement.averageDistanceMeters() is over 3 m, and
    // see which camera loses the most.
    // Changed in 2027: the field's origin is its center, so x runs from -length/2 to +length/2
    // and y from -width/2 to +width/2 (in 2026 both started at 0 in the blue corner).
    return Math.abs(pose.getX()) <= field.getFieldLength() / 2.0
        && Math.abs(pose.getY()) <= field.getFieldWidth() / 2.0;
  }

  /**
   * How much to trust a measurement, as standard deviations for x, y (meters) and heading
   * (radians): the error we expect. Bigger means "trust it less".
   */
  private Matrix<N3, N1> trust(SimulatedCamera.Measurement measurement, double trustMetersAt1m) {
    // The same shape as a camera's real error: worse with distance squared, better with more
    // tags. Each camera brings its own trustMetersAt1m, so the noisier back camera counts for
    // less than the front one at the same distance. We divide by the tag count (not its square
    // root) to lean a little harder on multi-tag measurements, which are much less likely to be
    // badly wrong.
    double distance = measurement.averageDistanceMeters();
    double xy = trustMetersAt1m * distance * distance / measurement.tags().size();
    // The gyro knows the heading far better than a camera does, so all but ignore vision's.
    // VecBuilder.fill(x, y, heading) builds the 3-by-1 column the estimator expects. A million
    // radians of expected error means "ignore the heading part completely".
    return VecBuilder.fill(xy, xy, 1e6);
  }
}
