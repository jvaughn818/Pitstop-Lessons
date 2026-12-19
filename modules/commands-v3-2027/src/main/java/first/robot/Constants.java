// Pitstop training lesson: Commands v3: Elevator and Arm (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

// Changed in 2027: DCMotor is in org.wpilib.math.system (was
// edu.wpi.first.math.system.plant), and Units in org.wpilib.math.util.
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

/**
 * Numbers that describe the robot. Change them here, not scattered through the code.
 *
 * <p>Each mechanism gets its own nested class, so the code reads {@code Constants.Elevator.kP}
 * or, after a {@code static import}, just {@code kP}. The {@code k} prefix is a common FRC habit
 * that marks a value as a constant. Names end with their unit ({@code Meters}, {@code Kg}, {@code
 * Radians}) so you never have to guess.
 */
public final class Constants {
  private Constants() {}

  private static final double kGravity = 9.81; // m/s^2

  /** A two-motor elevator that lifts a carriage on a cable drum. */
  public static final class Elevator {
    private Elevator() {}

    // The physical robot. The simulator uses these to decide how the carriage moves.
    public static final DCMotor kMotor = DCMotor.getKrakenX60(2);
    public static final double kGearing = 10.0; // 10 motor turns per drum turn
    public static final double kCarriageMassKg = 6.0;
    public static final double kDrumRadiusMeters = UnitConversions.inchesToMeters(1.0);
    public static final double kMinHeightMeters = 0.0;
    public static final double kMaxHeightMeters = 1.25;

    /** How fast the motion profile lets the elevator move and speed up. */
    // TRY IT: raise this and watch setpoint (blue) and actual (green) pull apart in the graphs.
    public static final double kMaxVelocityMetersPerSecond = 1.5;

    public static final double kMaxAccelerationMetersPerSecondSquared = 4.0;

    /** Feedback: volts per meter of error from the profile. */
    public static final double kP = 40.0;

    // Feedforward. A real team measures these with SysId. Here they come straight from the motor
    // model, so they match the simulator:
    //   kS: volts to overcome friction (the simulator has none, so 0).
    //   kG: volts to hold the carriage still against gravity.
    //   kV: volts per meter/second of speed.
    // TRY IT: set kG to 0. The carriage sags below its goal and PID alone holds it up, badly.
    // Changed in 2027: DCMotor's fields are Kt, R and Kv (were KtNMPerAmp, rOhms and
    // KvRadPerSecPerVolt). The units are the same: N*m per amp, ohms, rad/s per volt.
    public static final double kS = 0.0;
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
    public static final double kMinAngleRadians = UnitConversions.degreesToRadians(-75.0);
    public static final double kMaxAngleRadians = UnitConversions.degreesToRadians(90.0);

    public static final double kMaxVelocityRadiansPerSecond = UnitConversions.degreesToRadians(180.0);
    public static final double kMaxAccelerationRadiansPerSecondSquared =
        UnitConversions.degreesToRadians(360.0);

    /** Feedback: volts per radian of error from the profile. */
    // TRY IT: set kP to 0. Feedforward alone gets close, because it came from the same model.
    public static final double kP = 20.0;

    // Feedforward from the motor model. Gravity pulls hardest when the arm is level, so kG is
    // the voltage to hold it level and the code multiplies it by cos(angle).
    public static final double kS = 0.0;
    public static final double kG =
        kMassKg * kGravity * (kLengthMeters / 2) / kGearing / kMotor.Kt * kMotor.R;
    public static final double kV = kGearing / kMotor.Kv;
  }

  /** The driver's controller, from the Driver Station's Controller panel. */
  public static final class Controls {
    private Controls() {}

    public static final int kDriverControllerPort = 0;
  }
}
