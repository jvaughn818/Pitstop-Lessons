// Pitstop training lesson: PathPlanner Autos (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

// Changed in 2027: WPILib's math is under org.wpilib.math (was edu.wpi.first.math). DCMotor is
// in org.wpilib.math.system (was edu.wpi.first.math.system.plant), and Units in
// org.wpilib.math.util.
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

/**
 * Every number that describes the robot, in one place. Change them here, not scattered through the
 * code.
 *
 * <p>Each nested class belongs to one part of the robot ({@code Drive}, {@code Elevator}, {@code
 * Arm}, {@code Intake}, ...). Other files import just the values they need, for example {@code
 * import static first.robot.Constants.Path.kTranslationP;}. Names start with {@code k}, a WPILib
 * habit, and end with their unit, so {@code kMaxHeightMeters} can't be mistaken for inches.
 *
 * <p>What is <em>not</em> here: the paths, the autos and their speed limits. Those live in the
 * PathPlanner tab, saved under {@code src/main/deploy/pathplanner/}.
 */
public final class Constants {
  private Constants() {}

  /** m/s^2: how fast gravity speeds up a falling object. */
  private static final double kGravity = 9.81;

  /** The drivetrain: a square swerve chassis with four identical modules. */
  public static final class Drive {
    private Drive() {}

    /** Distance between the left and right wheels. */
    public static final double kTrackWidthMeters = Units.inchesToMeters(22.75);

    /** Distance between the front and back wheels. */
    public static final double kWheelBaseMeters = Units.inchesToMeters(22.75);

    public static final double kWheelRadiusMeters = Units.inchesToMeters(2.0);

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

    /** Where the robot starts on the field (meters from the blue alliance corner). */
    // PathPlanner's paths start here too, at the "Start" waypoint (2, 4).
    // Changed in 2027: Rotation2d.ZERO (was Rotation2d.kZero).
    public static final Pose2d kStartingPose = new Pose2d(2.0, 4.0, Rotation2d.ZERO);
  }

  /**
   * How hard PathPlanner's path follower corrects. The paths themselves, and how fast they drive,
   * live in the PathPlanner tab (src/main/deploy/pathplanner/), not here.
   *
   * <p>These are the P gains of {@code PPHolonomicDriveController}, set up in {@code
   * Drivetrain.configurePathPlanner}: the same feedforward-plus-P idea as {@code FollowPath} in the
   * Swerve Paths lesson.
   */
  public static final class Path {
    private Path() {}

    /** Extra speed (m/s) per meter the robot is off the path, in x and in y. */
    // TRY IT: set this to 0.0. With no correction, the robot drifts from the ghost.
    public static final double kTranslationP = 5.0;

    /** Spin speed (rad/s) per radian the robot's heading is off. */
    public static final double kHeadingP = 5.0;
  }

  /** A two-motor elevator that lifts a carriage on a cable drum. */
  public static final class Elevator {
    private Elevator() {}

    public static final DCMotor kMotor = DCMotor.getKrakenX60(2);
    // Motor turns per drum turn.
    public static final double kGearing = 10.0;
    public static final double kCarriageMassKg = 6.0;
    public static final double kDrumRadiusMeters = Units.inchesToMeters(1.0);
    public static final double kMinHeightMeters = 0.0;
    public static final double kMaxHeightMeters = 1.25;

    /** How fast the motion profile lets the elevator move and speed up. */
    public static final double kMaxVelocityMetersPerSecond = 1.5;

    public static final double kMaxAccelerationMetersPerSecondSquared = 4.0;

    /** Feedback: volts per meter of error from the profile. */
    public static final double kP = 40.0;

    // Feedforward. A real team measures these with SysId. Here they come straight from the motor
    // model, so they match the simulator:
    //   kS: volts to overcome friction (the simulator has none, so 0).
    //   kG: volts to hold the carriage still against gravity. Weight (m x g) times drum radius is
    //       the torque at the drum; divide by the gearing for the torque at the motor, by Kt for
    //       the current that makes it, and times R for the voltage that drives that current.
    //   kV: volts per meter/second of speed: the motor's back-EMF at that speed.
    public static final double kS = 0.0;
    // Changed in 2027: DCMotor's fields are Kt, R and Kv (were KtNMPerAmp, rOhms and
    // KvRadPerSecPerVolt). The units are the same: N*m per amp, ohms, rad/s per volt.
    public static final double kG =
        kCarriageMassKg * kGravity * kDrumRadiusMeters / kGearing / kMotor.Kt
            * kMotor.R;
    public static final double kV = kGearing / (kDrumRadiusMeters * kMotor.Kv);
  }

  /** A single-jointed arm on the elevator carriage. Angles are from horizontal, up positive. */
  public static final class Arm {
    private Arm() {}

    public static final DCMotor kMotor = DCMotor.getKrakenX60(1);
    public static final double kGearing = 60.0;
    public static final double kLengthMeters = 0.5;
    public static final double kMassKg = 2.0;
    // The hard stops: -75 deg (hanging down) to 90 deg (straight up).
    public static final double kMinAngleRadians = Units.degreesToRadians(-75.0);
    public static final double kMaxAngleRadians = Units.degreesToRadians(90.0);

    // Half a turn per second, at most; full speed after half a second of speeding up.
    public static final double kMaxVelocityRadiansPerSecond = Units.degreesToRadians(180.0);
    public static final double kMaxAccelerationRadiansPerSecondSquared =
        Units.degreesToRadians(360.0);

    /** Feedback: volts per radian of error from the profile. */
    public static final double kP = 20.0;

    // Feedforward from the motor model. Gravity pulls hardest when the arm is level, so kG is
    // the voltage to hold it level and the code multiplies it by cos(angle). The arm's weight acts
    // at its middle, hence kLengthMeters / 2.
    public static final double kS = 0.0;
    // Changed in 2027: kMotor.Kt, R and Kv (were KtNMPerAmp, rOhms and KvRadPerSecPerVolt).
    public static final double kG =
        kMassKg * kGravity * (kLengthMeters / 2) / kGearing / kMotor.Kt * kMotor.R;
    public static final double kV = kGearing / kMotor.Kv;
  }

  /** Rollers on the end of the arm that grab and release game pieces. */
  public static final class Intake {
    private Intake() {}

    public static final DCMotor kMotor = DCMotor.getKrakenX60(1);
    public static final double kGearing = 3.0;

    /** How hard the rollers are to spin up, in kg*m^2. */
    public static final double kMomentOfInertia = 0.002;

    /** Volts to pull a piece in (positive) and to push it out (negative). */
    public static final double kIntakeVolts = 8.0;

    public static final double kEjectVolts = -8.0;

    /** The DIO port the beam-break sensor is wired to. */
    public static final int kBeamBreakChannel = 0;

    /** Simulation only: roller speed (rad/s) that grabs or lets go of a piece. */
    public static final double kGrabRadiansPerSecond = 50.0;
  }

  /** Superstructure positions: elevator height in meters, arm angle in degrees. */
  public static final class Positions {
    private Positions() {}

    // Stow: everything down and tucked in, safe for driving.
    public static final double kStowHeightMeters = 0.0;
    public static final double kStowArmDegrees = -60.0;
    // Intake: elevator down, arm reaching out toward the floor.
    public static final double kIntakeHeightMeters = 0.0;
    public static final double kIntakeArmDegrees = -30.0;
    // Score: elevator near the top, arm tilted up toward the goal.
    public static final double kScoreHeightMeters = 1.15;
    public static final double kScoreArmDegrees = 60.0;
  }

  /**
   * The simulated game: where pieces are picked up and where they are scored.
   *
   * <p>The PathPlanner paths end at these same spots ("Pickup" and "Goal" waypoints). If you move
   * one here, move the matching waypoint in the PathPlanner tab too: the paths don't read these.
   */
  public static final class Field {
    private Field() {}

    /** Where the robot stands to pick up a piece, facing the loading station. */
    public static final Pose2d kPickupPose = new Pose2d(2.5, 1.5, Rotation2d.k180deg);

    /** Where the robot stands to score, facing the goal. */
    public static final Pose2d kScoringPose = new Pose2d(5.0, 5.5, Rotation2d.ZERO);

    /** How close (meters) the robot has to be to one of those spots to use it. */
    public static final double kReachMeters = 0.5;
  }

  /** The driver's controller, from the Driver Station's Controller panel. */
  public static final class Controls {
    private Controls() {}

    public static final int kDriverControllerPort = 0;

    /** Stick values smaller than this count as zero, so the robot doesn't creep. */
    public static final double kDeadband = 0.1;
  }
}
