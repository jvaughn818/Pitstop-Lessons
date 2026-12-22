// Pitstop training lesson: Vision: AprilTags and Pose Estimation (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

// Changed in 2027: math classes are in org.wpilib.math.* (was edu.wpi.first.math.*), and
// DCMotor is in org.wpilib.math.system (was edu.wpi.first.math.system.plant).
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

/**
 * Every number that describes the robot, the simulated world and the camera, in one place. Change
 * them here, not scattered through the code. Most of the experiments in the README's <i>Things to
 * try</i> are in this file.
 *
 * <p>Units are in the names: meters, seconds, degrees, radians. Field positions are measured from
 * the blue alliance corner: +x toward the red alliance wall, +y to the left as seen from blue.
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
     * FRC carpet has a grain, like a rug. Driving over it pushes the robot slightly toward the red
     * alliance wall (+x), however it drives: this many meters for every meter it travels. Wheels
     * can't feel it, so wheel odometry drifts further and further from the truth.
     */
    // TRY IT: set this to 0 (and kWheelTraction to 1.0).
    public static final double kCarpetDriftPerMeter = 0.02;
  }

  /** The camera on the front of the robot, and how much to trust what it sees. */
  public static final class Vision {
    private Vision() {}

    /** Where the camera sits on the robot: 0.3 m forward of center, facing forward. */
    // A Transform2d is "move this far (x forward, y left), then turn this much", measured from
    // the robot's center. A camera facing backwards would turn 180 deg.
    // Changed in 2027: Rotation2d.ZERO (was Rotation2d.kZero).
    public static final Transform2d kRobotToCamera = new Transform2d(0.3, 0.0, Rotation2d.ZERO);

    /** How wide the camera sees, left to right. */
    // Tags up to 35 deg either side of straight ahead are in the picture.
    public static final double kHorizontalFovDegrees = 70.0;

    /** Tags further away than this are too small to read. */
    public static final double kMaxRangeMeters = 5.0;

    /** A tag seen more edge-on than this can't be read. */
    // 0 deg means looking straight at the tag's face; 90 deg would be exactly edge-on.
    public static final double kMaxViewAngleDegrees = 60.0;

    /** How long after the picture is taken the robot code gets the result. */
    // 40 ms is two robot loops. At 4 m/s the robot moves 16 cm in that time, which is why each
    // measurement carries the time its picture was taken.
    public static final double kLatencySeconds = 0.04;

    /** The simulated camera's error (standard deviation) for a tag 1 m away. */
    // This is how good the camera really is. The robot code can't read it; it has to guess with
    // kTrustMetersAt1m below.
    // TRY IT: raise this to make a worse camera, then reject far measurements in
    // Vision.isPlausible().
    public static final double kNoiseMetersAt1m = 0.03;

    /**
     * How much the pose estimator trusts vision: the expected error (standard deviation) of an
     * estimate from one tag 1 m away. Further tags and fewer tags are trusted less.
     */
    // A standard deviation is the size of a typical error: about 2 measurements in 3 land within
    // one standard deviation of the truth. Smaller means "I trust this more".
    // TRY IT: try 0.001 (trust vision completely: the robot jitters) and 10.0 (barely trust it:
    // it drifts like the orange ghost). Find a value that is steady and still corrects.
    public static final double kTrustMetersAt1m = 0.05;
  }

  /** The driver's controller, from the Driver Station's Controller panel. */
  public static final class Controls {
    private Controls() {}

    public static final int kDriverControllerPort = 0;

    /** Stick values smaller than this count as zero, so the robot doesn't creep. */
    public static final double kDeadband = 0.1;
  }
}
