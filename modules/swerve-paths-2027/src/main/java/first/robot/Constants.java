// Pitstop training lesson: Swerve Paths (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

// Changed in 2027: package first.robot (was frc.robot).
package first.robot;

// Changed in 2027: the math classes are in org.wpilib.math (was edu.wpi.first.math), and DCMotor
// is in org.wpilib.math.system (was edu.wpi.first.math.system.plant).
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

/**
 * Numbers that describe the robot. Change them here, not scattered through the code.
 *
 * <p>Each group is a nested class, so code reads {@code Constants.Path.kTranslationP} (or imports
 * it statically and writes just {@code kTranslationP}). The {@code k} prefix is the WPILib habit
 * for "this is a constant". The units are in the names: meters, seconds, radians.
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

    // A 4-inch wheel, so the radius is 2 inches.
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

    // One full turn (2 x pi radians) per second.
    public static final double kMaxAngularSpeedRadiansPerSecond = 2 * Math.PI;

    /**
     * Where the robot starts on the field (meters from the field's center). Every path in
     * this lesson starts here, so each auto resets odometry to this pose first.
     */
    // Changed in 2027: the field's origin is its center, +x toward the blue wall, so 2 m out from
    // the blue wall, halfway across, facing red is (6.3, 0.0) at 180 degrees (was (2.0, 4.0) at
    // 0 from the blue corner).
    public static final Pose2d kStartingPose = new Pose2d(6.3, 0.0, Rotation2d.k180deg);
  }

  /** Autonomous paths: how fast they drive and how hard the follower corrects. */
  public static final class Path {
    private Path() {}

    /**
     * Top speed and acceleration along a path. Lower than the drivetrain's limits, so the robot
     * has spare speed left over for the follower's corrections.
     */
    // TRY IT: raise this to 4.5, above the drivetrain's 4.0, and watch the robot fall behind.
    public static final double kMaxSpeedMetersPerSecond = 3.0;

    // m/s^2. The trajectory speeds up and slows down no faster than this.
    public static final double kMaxAccelerationMetersPerSecondSquared = 2.0;

    /**
     * Extra speed (m/s) per meter the robot is off the path, in x and in y. This is the P of the
     * follower's feedback: 0.5 m off adds 1 m/s toward the path.
     */
    // TRY IT: set this to 0.0 (feedforward only), then try 6.0.
    public static final double kTranslationP = 2.0;

    /** Spin speed (rad/s) per radian the robot's heading is off. */
    public static final double kHeadingP = 4.0;
  }

  /** The driver's controller, from the Driver Station's Controller panel. */
  public static final class Controls {
    private Controls() {}

    public static final int kDriverControllerPort = 0;

    /** Stick values smaller than this count as zero, so the robot doesn't creep. */
    public static final double kDeadband = 0.1;
  }
}
