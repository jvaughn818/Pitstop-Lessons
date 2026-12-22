// Pitstop training lesson: Swerve Drive with Commands v3 (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

// Changed in 2027: the math library is org.wpilib.math (was edu.wpi.first.math), and DCMotor
// moved to org.wpilib.math.system (was edu.wpi.first.math.system.plant).
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

/**
 * Numbers that describe the robot. Change them here, not scattered through the code.
 *
 * <p>Each part of the robot gets its own nested class, so the code reads {@code
 * Constants.Drive.kWheelRadiusMeters} or, after a {@code static import}, just {@code
 * kWheelRadiusMeters}. The {@code k} prefix is a common FRC habit that marks a value as a
 * constant. Names end with their unit ({@code Meters}, {@code MetersPerSecond}, {@code
 * RadiansPerSecond}) so you never have to guess.
 */
public final class Constants {
  private Constants() {}

  /** The drivetrain: a square swerve chassis with four identical modules. */
  public static final class Drive {
    private Drive() {}

    // The chassis size tells kinematics where each wheel is. When the robot spins, wheels far
    // from the center have to move faster, so these numbers change every wheel's speed.

    /** Distance between the left and right wheels. */
    public static final double kTrackWidthMeters = UnitConversions.inchesToMeters(22.75);

    /** Distance between the front and back wheels. */
    public static final double kWheelBaseMeters = UnitConversions.inchesToMeters(22.75);

    // A 4 inch wheel. One wheel turn rolls the robot 2 * pi * radius, about 0.32 m.
    public static final double kWheelRadiusMeters = UnitConversions.inchesToMeters(2.0);

    /** Motor turns per wheel turn (a common "L2" swerve gearing). */
    public static final double kDriveGearRatio = 6.75;

    /** Motor turns per full turn of the module. */
    public static final double kSteerGearRatio = 150.0 / 7.0;

    /** One Kraken X60 drives each wheel and one steers each module. */
    public static final DCMotor kDriveMotor = DCMotor.getKrakenX60(1);

    public static final DCMotor kSteerMotor = DCMotor.getKrakenX60(1);

    /** The fastest we let the robot drive and spin. */
    // TRY IT: lower this (try 2.0 or 1.0) and feel how driving changes.
    public static final double kMaxSpeedMetersPerSecond = 4.0;

    // One full turn (2 * pi radians) per second at full stick.
    public static final double kMaxAngularSpeedRadiansPerSecond = 2 * Math.PI;

    /** Where the robot starts on the field (meters from the field's center). */
    // A Pose2d is a position (x, y) plus a heading. 180 degrees means facing straight down the
    // field, away from the blue driver station wall.
    // Changed in 2027: the field's origin is its center, +x toward the blue wall, so 2 m out from
    // the blue wall, halfway across, facing red is (6.3, 0.0) at 180 degrees (was (2.0, 4.0) at
    // 0 from the blue corner).
    public static final Pose2d kStartingPose = new Pose2d(6.3, 0.0, Rotation2d.k180deg);
  }

  /** The driver's controller, from the Driver Station's Controller panel. */
  public static final class Controls {
    private Controls() {}

    public static final int kDriverControllerPort = 0;

    /** Stick values smaller than this count as zero, so the robot doesn't creep. */
    public static final double kDeadband = 0.1;
  }
}
