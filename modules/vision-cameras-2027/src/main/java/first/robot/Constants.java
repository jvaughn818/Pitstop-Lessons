// Pitstop training lesson: Vision: Two Cameras (2027 / SystemCore)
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
    public static final double kWheelTraction = 0.97;

    /**
     * FRC carpet has a grain, like a rug. Driving over it pushes the robot slightly toward the red
     * alliance wall (+x), however it drives: this many meters for every meter it travels. Wheels
     * can't feel it, so wheel odometry drifts further and further from the truth.
     */
    public static final double kCarpetDriftPerMeter = 0.02;
  }

  /** The camera on the front of the robot, and how much to trust what it sees. */
  public static final class Vision {
    private Vision() {}

    /** Where the front camera sits on the robot: 0.3 m forward of center, facing forward. */
    // A Transform2d is "move this far (x forward, y left), then turn this much", measured from
    // the robot's center. The camera code uses it to turn "where the robot is" into "where the
    // camera is", and a real camera's software uses the same numbers the other way round.
    // Changed in 2027: Rotation2d.ZERO (was Rotation2d.kZero).
    public static final Transform2d kRobotToFrontCamera =
        new Transform2d(0.3, 0.0, Rotation2d.ZERO);

    /** Where the back camera sits: 0.3 m behind center (negative x), turned to face backward. */
    // TRY IT: make it a side camera instead. new Transform2d(0.0, 0.3,
    // Rotation2d.fromDegrees(90.0)) sits 0.3 m to the left of center, facing left.
    public static final Transform2d kRobotToBackCamera =
        new Transform2d(-0.3, 0.0, Rotation2d.fromDegrees(180.0));

    /** How wide each camera sees, left to right. */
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

    /** The simulated front camera's error (standard deviation) for a tag 1 m away. */
    // This is how good each camera really is. The robot code can't read it; it has to guess with
    // the trust values below.
    public static final double kFrontNoiseMetersAt1m = 0.03;

    /** The back camera is a cheaper, lower-resolution one: more error at the same distance. */
    // TRY IT: make the back camera much worse (0.15), leave its trust alone, and watch the
    // estimate twitch whenever only the back camera sees tags. Then raise its trust to match.
    public static final double kBackNoiseMetersAt1m = 0.05;

    /**
     * How much the pose estimator trusts the front camera: the expected error (standard deviation)
     * of an estimate from one tag 1 m away. Further tags and fewer tags are trusted less.
     */
    // A standard deviation is the size of a typical error: about 2 measurements in 3 land within
    // one standard deviation of the truth. Smaller means "I trust this more". Each camera gets its
    // own value, because a worse camera deserves less trust.
    public static final double kFrontTrustMetersAt1m = 0.05;

    /** How much the pose estimator trusts the back camera; it is noisier, so less. */
    public static final double kBackTrustMetersAt1m = 0.08;
  }

  /** The driver's controller, from the Driver Station's Controller panel. */
  public static final class Controls {
    private Controls() {}

    public static final int kDriverControllerPort = 0;

    /** Stick values smaller than this count as zero, so the robot doesn't creep. */
    public static final double kDeadband = 0.1;
  }
}
