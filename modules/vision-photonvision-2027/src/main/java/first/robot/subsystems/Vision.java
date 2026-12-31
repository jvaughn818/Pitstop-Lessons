// Pitstop training lesson: Vision: PhotonVision (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Vision.kCameraName;
import static first.robot.Constants.Vision.kMaxAmbiguity;
import static first.robot.Constants.Vision.kMaxSingleTagDistanceMeters;
import static first.robot.Constants.Vision.kMultiTagTrustMeters;
import static first.robot.Constants.Vision.kRobotToCamera;
import static first.robot.Constants.Vision.kSingleTagTrustMeters;

import first.robot.vision.VisionSim;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
// Changed in 2027: SubsystemBase is in org.wpilib.command2 (was edu.wpi.first.wpilibj2.command).
import org.wpilib.command2.SubsystemBase;
// Changed in 2027: Field and Fields from org.wpilib.fields (were AprilTagFieldLayout and
// AprilTagFields from edu.wpi.first.apriltag).
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.framework.RobotBase;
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
 * Reads the PhotonVision camera and turns what it sees into pose measurements for the drivetrain.
 *
 * <p>Every result the camera has sent since the last loop goes through four steps: work out where
 * the robot is ({@link PhotonPoseEstimator}), throw away results that can't be right, decide how
 * much to trust the rest, and hand them to {@link Drivetrain#addVisionMeasurement}.
 *
 * <p>This is the code you'd run on a real robot. In simulation {@link VisionSim} plays the
 * coprocessor; nothing here knows the difference.
 */
public class Vision extends SubsystemBase {
  /** Where measurements go: the drivetrain's pose estimator. */
  @FunctionalInterface
  public interface MeasurementConsumer {
    void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
  }

  // Where every AprilTag is on the 2026 field. The pose estimator needs it to turn "I see tag 10
  // over there" into "so the robot is here". A real coprocessor needs the same layout uploaded.
  // Changed in 2027: Field.loadField(Fields.FRC_2026_REBUILT_WELDED) (was
  // AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField)).
  private final Field field = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

  // The robot code's side of the camera. It reads the results PhotonVision publishes under
  // /photonvision/front in NetworkTables. The name must match the camera's name in PhotonVision.
  private final PhotonCamera camera = new PhotonCamera(kCameraName);

  // Turns a result (which tags, where their corners are in the picture) into a robot pose. It
  // needs the field layout and where the camera is mounted on the robot.
  // Changed in 2027: PhotonLib takes a Field (was an AprilTagFieldLayout).
  private final PhotonPoseEstimator poseEstimator = new PhotonPoseEstimator(field, kRobotToCamera);

  private final Supplier<Pose2d> truePose;
  private final MeasurementConsumer consumer;

  // Only created in simulation. On a real robot the coprocessor does this job.
  private final VisionSim sim;

  /**
   * @param truePose where the simulated robot really is (only the simulator may use this)
   * @param consumer where accepted measurements go
   */
  public Vision(Supplier<Pose2d> truePose, MeasurementConsumer consumer) {
    this.truePose = truePose;
    this.consumer = consumer;
    sim = RobotBase.isSimulation() ? new VisionSim(camera, field) : null;
  }

  /** Runs every loop: handle every result the camera has sent since last time. */
  @Override
  public void periodic() {
    // The camera takes 30 pictures a second and the robot runs 50 loops a second, so this list
    // usually holds zero or one result, and sometimes two. Every one is worth using.
    for (PhotonPipelineResult result : camera.getAllUnreadResults()) {
      handle(result);
    }
  }

  /** Simulation only: let the simulated camera take its pictures. */
  @Override
  public void simulationPeriodic() {
    sim.update(truePose.get());
  }

  private void handle(PhotonPipelineResult result) {
    // Telemetry for AdvantageScope: the tags in this picture (the green lines) and how many.
    Telemetry.log("Vision/VisibleTags", tagPoses(result.getTargets()), Pose3d.struct);
    Telemetry.log("Vision/TagCount", result.getTargets().size());

    // Several tags: PhotonVision has already solved for the camera using every tag's corners
    // together (the "multi-tag" result). That is the best answer when there is one.
    Optional<EstimatedRobotPose> estimate = poseEstimator.estimateCoprocMultiTagPose(result);
    // One tag: work it out from that tag alone. A single square can look nearly the same from
    // two places; "lowest ambiguity" picks the tag PhotonVision is surest about.
    // TRY IT: replace this with estimateClosestToCameraHeightPose(result) and compare.
    if (estimate.isEmpty()) {
      estimate = poseEstimator.estimateLowestAmbiguityPose(result);
    }
    if (estimate.isEmpty()) {
      // No tags in this picture. The pose estimator carries on with odometry alone.
      Telemetry.log("Vision/Accepted", false);
      return;
    }

    EstimatedRobotPose measurement = estimate.get();
    // The robot drives on a flat floor, so drop the height and tilt: toPose2d().
    Pose2d pose = measurement.estimatedPose.toPose2d();
    Telemetry.log("Vision/EstimatedPose", pose, Pose2d.struct);
    Telemetry.log("Vision/Strategy", measurement.strategy.name());

    boolean accepted = isPlausible(pose, measurement.targetsUsed);
    Telemetry.log("Vision/Accepted", accepted);
    if (accepted) {
      // timestampSeconds is when the picture was taken, not now, so the estimator compares it
      // with where odometry said the robot was at that moment.
      Matrix<N3, N1> stdDevs = trust(measurement.targetsUsed, isMultiTag(measurement));
      consumer.accept(pose, measurement.timestampSeconds, stdDevs);
    }
  }

  /** Throw away measurements that can't be right. A bad one pulls the pose estimate off. */
  private boolean isPlausible(Pose2d pose, List<PhotonTrackedTarget> targets) {
    // The robot can't be outside the field.
    // Changed in 2027: the field's origin is its center, so x runs from -length/2 to +length/2
    // and y from -width/2 to +width/2 (in 2026 both started at 0 in the blue corner).
    double halfLength = field.getFieldLength() / 2.0;
    double halfWidth = field.getFieldWidth() / 2.0;
    if (Math.abs(pose.getX()) > halfLength || Math.abs(pose.getY()) > halfWidth) {
      return false;
    }
    if (targets.size() == 1) {
      PhotonTrackedTarget target = targets.get(0);
      // A single tag seen nearly square-on can't say which side of it the camera is on.
      if (target.getPoseAmbiguity() > kMaxAmbiguity) {
        return false;
      }
      // A single far tag is only a few pixels wide: small corner errors make big pose errors.
      if (distanceTo(target) > kMaxSingleTagDistanceMeters) {
        return false;
      }
    }
    return true;
  }

  /**
   * How much to trust a measurement, as standard deviations for x, y (meters) and heading
   * (radians): the error we expect. Bigger means "trust it less".
   */
  private Matrix<N3, N1> trust(List<PhotonTrackedTarget> targets, boolean multiTag) {
    // Worse with distance squared: a tag twice as far away is a quarter of the size in the
    // picture. Better with more tags, and much better when they were solved together.
    double distance = averageDistance(targets);
    double atOneMeter = multiTag ? kMultiTagTrustMeters : kSingleTagTrustMeters;
    double xy = atOneMeter * Math.max(1.0, distance * distance) / targets.size();
    // The gyro knows the heading far better than a camera does, so ignore vision's heading.
    return VecBuilder.fill(xy, xy, 1e6);
  }

  private static boolean isMultiTag(EstimatedRobotPose measurement) {
    return measurement.strategy == PhotonPoseEstimator.PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR;
  }

  /** How far the camera is from a tag, in meters. */
  private static double distanceTo(PhotonTrackedTarget target) {
    // bestCameraToTarget is where the tag is, seen from the camera: its length is the distance.
    return target.getBestCameraToTarget().getTranslation().getNorm();
  }

  private static double averageDistance(List<PhotonTrackedTarget> targets) {
    double total = 0.0;
    for (PhotonTrackedTarget target : targets) {
      total += distanceTo(target);
    }
    return total / targets.size();
  }

  /** Where each seen tag is on the field, for AdvantageScope's green lines. */
  private Pose3d[] tagPoses(List<PhotonTrackedTarget> targets) {
    List<Pose3d> poses = new ArrayList<>();
    for (PhotonTrackedTarget target : targets) {
      // Changed in 2027: field.getTagPose(id) (was layout.getTagPose(id)).
      field.getTagPose(target.getFiducialId()).ifPresent(poses::add);
    }
    return poses.toArray(new Pose3d[0]);
  }
}
