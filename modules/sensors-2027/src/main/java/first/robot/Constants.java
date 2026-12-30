// Pitstop training lesson: Sensors: Encoders, Gyro and Limit Switch (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

// Changed in 2027: geometry is in org.wpilib.math.geometry (was edu.wpi.first.math.geometry),
// and Units is UnitConversions in org.wpilib.math.util.
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.UnitConversions;

/**
 * Numbers that describe the robot. Change them here, not scattered through the code.
 *
 * <p>Each part of the robot gets its own nested class, so the code reads {@code
 * Constants.Drive.kWheelDiameterMeters} or, after a {@code static import}, just {@code
 * kWheelDiameterMeters}. The {@code k} prefix is a common FRC habit that marks a value as a
 * constant. Names end with their unit ({@code Meters}, {@code Degrees}, {@code Volts}) so you never
 * have to guess.
 */
public final class Constants {
  private Constants() {}

  /** A kitbot-style tank drive: two CIM motors per side, 8.45:1 gearboxes, 6 inch wheels. */
  public static final class Drive {
    private Drive() {}

    // TRY IT: set this to 3 inches, as if you'd measured the wheel's radius instead of its
    // diameter, and run "Drive 2 m". The encoders now say every meter is half a meter, so the
    // robot really drives 4 m: on the Field tab the solid robot (where odometry thinks it is) and
    // the ghost (where it really is) come apart.
    public static final double kWheelDiameterMeters = UnitConversions.inchesToMeters(6.0);

    // Sensor wiring. Every sensor plugs into a numbered port on the controller, and the code has
    // to use the same number. A quadrature encoder needs two ports (its A and B signals).
    public static final int kLeftEncoderChannelA = 0;
    public static final int kLeftEncoderChannelB = 1;
    public static final int kRightEncoderChannelA = 2;
    public static final int kRightEncoderChannelB = 3;

    /** Pulses the encoder counts for one turn of its shaft (a REV Through Bore Encoder). */
    public static final int kEncoderPulsesPerRevolution = 2048;

    // The encoder sits on the wheel's shaft, so one turn of the shaft is one turn of the wheel,
    // and the robot rolls one wheel circumference (pi x diameter, about 0.48 m).
    public static final double kMetersPerPulse =
        Math.PI * kWheelDiameterMeters / kEncoderPulsesPerRevolution;

    /** The most voltage the driving and turning commands use, out of the battery's 12 V. */
    public static final double kMaxAutoVolts = 6.0;

    // Drive a distance: volts per meter still to go. Close to the target the error is small, so
    // the robot slows down and stops on the spot instead of overshooting.
    public static final double kDistanceP = 8.0;

    /** "Close enough" for a distance: 3 cm. */
    public static final double kDistanceToleranceMeters = 0.03;

    // Hold a heading while driving straight: volts per radian the robot has swung off course.
    // TRY IT: set kSimRightSideStrength (below) to 0.8, then run "Drive 2 m" with this at 6 and
    // at 0. Without the gyro's help the robot curves right, about 40 degrees off course; with it,
    // the robot keeps pointing straight.
    public static final double kHeadingP = 6.0;

    // Turn to an angle: volts per radian still to turn, plus a little kD to brake as it gets
    // close. kD is volts per (radian per second).
    // TRY IT: set kTurnD to 0 and run "Turn 90 degrees". The robot no longer brakes, so it swings
    // a couple of degrees past 90 before settling back. Zoom in on the Gyro tab to see it.
    public static final double kTurnP = 8.0;

    public static final double kTurnD = 0.8;

    /** "Close enough" for a turn: 1 degree, while turning slower than 5 degrees a second. */
    public static final double kTurnToleranceDegrees = 1.0;

    public static final double kTurnRateToleranceDegreesPerSecond = 5.0;

    // Simulation only: how strong the right side's motors are compared with the left. Real
    // drivetrains are never perfectly matched; 1.0 is a perfect match, 0.8 is 20% weaker.
    public static final double kSimRightSideStrength = 1.0;

    /** Where the robot starts on the field (meters from the field's center). */
    // 2 m out from the blue driver station wall, halfway across, facing the red wall.
    // Changed in 2027: the field's origin is its center and +x points toward the blue wall (in
    // 2026 the origin was the blue corner and +x pointed toward red).
    public static final Pose2d kStartingPose = new Pose2d(6.3, 0.0, Rotation2d.k180deg);
  }

  /** Rollers that pull a game piece in, and a limit switch the piece presses when it's all in. */
  public static final class Intake {
    private Intake() {}

    /** The port the limit switch is wired to. */
    public static final int kLimitSwitchChannel = 4;

    public static final double kIntakeVolts = 8.0;
    public static final double kEjectVolts = -8.0;

    /** How long eject() runs the rollers outward. */
    public static final double kEjectSeconds = 0.5;

    // A switch's metal contacts bounce for a few milliseconds when they close, so one press can
    // read as several. The debouncer only believes a change once it has lasted this long.
    // TRY IT: set this to 0.0 and pick up a piece. "Got a game piece!" prints several times.
    public static final double kDebounceSeconds = 0.1;

    /** Simulation only: how long the rollers pull before the piece reaches the switch. */
    public static final double kSimSecondsToPickUp = 0.6;
  }

  /** The driver's controller, from the Driver Station's Controller panel. */
  public static final class Controls {
    private Controls() {}

    public static final int kDriverControllerPort = 0;

    /** Stick values smaller than this count as zero, so the robot doesn't creep. */
    public static final double kDeadband = 0.1;
  }
}
