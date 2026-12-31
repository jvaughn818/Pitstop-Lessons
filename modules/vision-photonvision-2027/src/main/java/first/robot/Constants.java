// Pitstop training lesson: Vision: PhotonVision (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

// Changed in 2027: math classes are in org.wpilib.math.* (was edu.wpi.first.math.*), and
// DCMotor is in org.wpilib.math.system (was edu.wpi.first.math.system.plant).
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

/**
 * Every number that describes the robot, the simulated world and the camera, in one place. Change
 * them here, not scattered through the code. Most of the experiments in the README's <i>Things to
 * try</i> are in this file.
 *
 * <p>Units are in the names: meters, seconds, degrees, radians. Field positions are measured from
 * the field's center: +x toward the blue alliance wall, +y to the left as seen from red.
 */
public final class Constants {
  private Constants() {}

  /** The drivetrain: a square swerve chassis with four identical modules. */
  public static final class Drive {
    private Drive() {}

    /** Distance between the left and right wheels. */
    public static final double kTrackWidthMeters = UnitConversions.inchesToMeters(22.75);

    /** Distance between the front and back wheels. */
    public static final double kWheelBaseMeters = UnitConversions.inchesToMeters(22.75);

    public static final double kWheelRadiusMeters = UnitConversions.inchesToMeters(2.0);

    /** Motor turns per wheel turn (a common "L2" swerve gearing). */
    public static final double kDriveGearRatio = 6.75;

    /** Motor turns per full turn of the module. */
    public static final double kSteerGearRatio = 150.0 / 7.0;

    /** One Kraken X60 drives each wheel and one steers each module. */
    public static final DCMotor kDriveMotor = DCMotor.getKrakenX60(1);

    public static final DCMotor kSteerMotor = DCMotor.getKrakenX60(1);

    /** The fastest we let the robot drive and spin. */
    public static final double kMaxSpeedMetersPerSecond = 4.0;

    // One full turn per second.
    public static final double kMaxAngularSpeedRadiansPerSecond = 2 * Math.PI;

    /** Where the robot starts on the field (meters from the field's center). */
    // Facing -x (toward the red wall), so the camera starts looking at the blue hub's tags.
    // Changed in 2027: the field's origin is its center, +x toward the blue wall, so 2 m out from
    // the blue wall, halfway across, facing red is (6.3, 0.0) at 180 degrees (was (2.0, 4.0) at
    // 0 from the blue corner).
    public static final Pose2d kStartingPose = new Pose2d(6.3, 0.0, Rotation2d.k180deg);
  }

  /** The simulated world: things a real robot doesn't get to choose. */
  public static final class Sim {
    private Sim() {}

    /**
     * How far the robot really travels for each meter its wheels report. Below 1.0 means the
     * wheels slip, so wheel odometry thinks the robot went further than it did.
     */
    // TRY IT: set this to 1.0 (and kCarpetDriftPerMeter to 0) for a perfect world. Does vision
    // still help?
    public static final double kWheelTraction = 0.97;

    /**
     * FRC carpet has a grain, like a rug. Driving over it pushes the robot slightly toward the blue
     * alliance wall (+x), however it drives: this many meters for every meter it travels. Wheels
     * can't feel it, so wheel odometry drifts further and further from the truth.
     */
    // TRY IT: set this to 0 (and kWheelTraction to 1.0).
    public static final double kCarpetDriftPerMeter = 0.02;
  }

  /** The PhotonVision camera on the front of the robot, and how much to trust what it sees. */
  public static final class Vision {
    private Vision() {}

    /** The camera's name. On a real robot it must match the name in PhotonVision's web page. */
    public static final String kCameraName = "front";

    /**
     * Where the camera sits on the robot: 0.3 m forward of center, 0.25 m up, tilted 15 deg up,
     * facing forward.
     */
    // A Transform3d is "move this far (x forward, y left, z up), then turn this much", measured
    // from the center of the robot on the floor. Rotation3d(roll, pitch, yaw) is in radians; a
    // negative pitch tilts the camera up (positive pitch points it at the floor). A camera facing
    // backwards would have a yaw of Math.PI.
    // Changed from Vision (2027): a Transform3d (was a Transform2d). PhotonLib works in 3D, so it
    // also needs the camera's height and tilt.
    // TRY IT: get the pitch sign wrong (+15 deg). The camera now looks at the floor: it sees far
    // fewer tags, and the poses it does report are off.
    public static final Transform3d kRobotToCamera =
        new Transform3d(
            new Translation3d(0.3, 0.0, 0.25), new Rotation3d(0.0, Math.toRadians(-15.0), 0.0));

    // The simulated camera. A real camera's PhotonVision settings and calibration take their
    // place. These describe a typical 960x720 global-shutter AprilTag camera.

    /** Picture size in pixels. */
    public static final int kResolutionWidth = 960;

    public static final int kResolutionHeight = 720;

    /** How wide the camera sees, corner to corner. */
    public static final double kDiagonalFovDegrees = 90.0;

    /**
     * How far off, in pixels, the camera finds each tag corner: on average, and how much that
     * varies. Real cameras are never perfect; this is what makes far tags noisy.
     */
    // TRY IT: raise kAverageErrorPixels to 1.5 for a badly calibrated camera. Watch the green
    // lines and the robot jitter, then reject far single-tag measurements in Vision.isPlausible().
    public static final double kAverageErrorPixels = 0.35;

    public static final double kErrorStdDevPixels = 0.10;

    /** Pictures per second, and how long each result takes to reach the robot code. */
    // 30 pictures a second is fewer than the robot's 50 loops a second, so some loops get no
    // new result and some get one; Vision handles every result it has not read yet.
    public static final double kFps = 30.0;

    public static final double kAverageLatencyMs = 35.0;
    public static final double kLatencyStdDevMs = 5.0;

    // How much the pose estimator trusts vision. A standard deviation is the size of a typical
    // error: about 2 measurements in 3 land within one standard deviation of the truth. Smaller
    // means "I trust this more".

    /** Expected error (meters) of a pose from several tags, 1 m away. */
    // Several tags at once (PhotonVision's "multi-tag" result) are far harder to get wrong.
    public static final double kMultiTagTrustMeters = 0.1;

    /** Expected error (meters) of a pose from a single tag, 1 m away. */
    // TRY IT: set kSingleTagTrustMeters to 0.1, the same as multi-tag. Drive past the hub with
    // only one tag in view and watch the robot jump around.
    public static final double kSingleTagTrustMeters = 0.5;

    /** A single tag further away than this is ignored. */
    public static final double kMaxSingleTagDistanceMeters = 4.0;

    /**
     * A single tag's pose can be ambiguous: two different camera positions see nearly the same
     * square. PhotonVision scores this from 0 (sure) to 1 (can't tell). Above this, ignore it.
     */
    public static final double kMaxAmbiguity = 0.2;
  }

  /** The driver's controller, from the Driver Station's Controller panel. */
  public static final class Controls {
    private Controls() {}

    public static final int kDriverControllerPort = 0;

    /** Stick values smaller than this count as zero, so the robot doesn't creep. */
    public static final double kDeadband = 0.1;
  }
}
