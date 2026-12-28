// Pitstop training lesson: Motor Controllers: TalonFX and SPARK MAX (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

// Changed in 2027: DCMotor is in org.wpilib.math.system (was
// edu.wpi.first.math.system.plant), and Units in org.wpilib.math.util.
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

/**
 * Numbers that describe the robot. Change them here, not scattered through the code.
 *
 * <p>The robot is the one from the Mechanisms lesson: the same elevator, arm, sizes and speed
 * limits. What changed is who runs the control loop. Here the motor controllers do it, so the
 * gains are written in the units each controller works in: the TalonFX in rotations of the
 * elevator's drum, the SPARK MAX in rotations of the arm's motor.
 *
 * <p>Each mechanism gets its own nested class, so the code reads {@code Constants.Elevator.kP}
 * or, after a {@code static import}, just {@code kP}. Names end with their unit so you never have
 * to guess.
 */
public final class Constants {
  private Constants() {}

  private static final double kGravity = 9.81; // m/s^2

  /** A Kraken X60 elevator, run by a CTRE TalonFX with Phoenix 6. */
  public static final class Elevator {
    private Elevator() {}

    /** The TalonFX's ID on the CAN bus. Every device on one bus needs a different ID. */
    public static final int kCanId = 1;

    // The physical robot. The simulator uses these to decide how the carriage moves.
    public static final DCMotor kMotor = DCMotor.getKrakenX60(1);
    public static final double kGearing = 10.0; // 10 motor turns per drum turn
    public static final double kCarriageMassKg = 6.0;
    public static final double kDrumRadiusMeters = UnitConversions.inchesToMeters(1.0);
    public static final double kMinHeightMeters = 0.0;
    public static final double kMaxHeightMeters = 1.25;

    /** One turn of the drum winds up this much cable: the carriage rises this far. */
    public static final double kMetersPerDrumRotation = 2 * Math.PI * kDrumRadiusMeters;

    // Motion Magic's limits, in drum rotations: the same 1.5 m/s and 4 m/s^2 as Mechanisms.
    // TRY IT: raise the cruise velocity and watch setpoint (blue) and actual (green) pull apart.
    public static final double kCruiseRotationsPerSecond = 1.5 / kMetersPerDrumRotation;
    public static final double kAccelerationRotationsPerSecondSquared =
        4.0 / kMetersPerDrumRotation;

    /** Feedback: volts per drum rotation of error (40 V per meter, as in Mechanisms). */
    public static final double kP = 40.0 * kMetersPerDrumRotation;

    // Feedforward from the motor model, so it matches the simulator:
    //   kG: volts to hold the carriage still against gravity.
    //   kV: volts per drum rotation per second.
    // TRY IT: set kG to 0. The carriage sags below its goal and PID alone holds it up, badly.
    public static final double kG =
        kCarriageMassKg * kGravity * kDrumRadiusMeters / kGearing / kMotor.Kt * kMotor.R;
    public static final double kV = kGearing * 2 * Math.PI / kMotor.Kv;

    /** "At the goal" means within this many meters. */
    public static final double kToleranceMeters = 0.02;
  }

  /** A NEO arm on the carriage, run by a REV SPARK MAX. Angles are from horizontal, up positive. */
  public static final class Arm {
    private Arm() {}

    /** The SPARK MAX's ID on the CAN bus. */
    public static final int kCanId = 2;

    public static final DCMotor kMotor = DCMotor.getNeo(1);
    public static final double kGearing = 60.0; // 60 motor turns per arm turn
    public static final double kLengthMeters = 0.5;
    public static final double kMassKg = 2.0;
    public static final double kMinAngleRadians = UnitConversions.degreesToRadians(-75.0);
    public static final double kMaxAngleRadians = UnitConversions.degreesToRadians(90.0);

    /** Motor rotations per radian of arm: the SPARK MAX counts motor rotations. */
    public static final double kMotorRotationsPerRadian = kGearing / (2 * Math.PI);

    // MAXMotion's limits, in motor RPM: the same 180 deg/s and 360 deg/s^2 as Mechanisms.
    // 180 deg/s is half an arm turn per second, so 30 motor turns per second, 1800 RPM.
    public static final double kCruiseVelocityRpm = 0.5 * kGearing * 60.0;
    public static final double kMaxAccelerationRpmPerSecond = 1.0 * kGearing * 60.0;

    /**
     * How far (motor rotations) the arm may fall behind MAXMotion's plan before the SPARK MAX
     * restarts the plan from wherever the arm is.
     */
    // Left at its default, the simulated arm runs away (REVLib 2026 and 2027 alike): the plan
    // keeps restarting from the arm's own speed. 3 motor rotations is 18 deg of arm.
    public static final double kAllowedProfileErrorRotations = 3.0;

    /** Feedback: output (-1 to 1) per motor rotation of error. 20 V/rad, as in Mechanisms. */
    // TRY IT: set kP to 0. The feedforward alone gets close, because it came from the same model.
    public static final double kP = 20.0 / kMotorRotationsPerRadian / 12.0;

    // Feedforward from the motor model. kCos is the volts to hold the arm level; the SPARK MAX
    // multiplies it by cos(angle) itself. kV is volts per motor RPM.
    public static final double kCos =
        kMassKg * kGravity * (kLengthMeters / 2) / kGearing / kMotor.Kt * kMotor.R;
    public static final double kV = 1.0 / UnitConversions.radiansPerSecondToRotationsPerMinute(kMotor.Kv);

    /** "At the goal" means within this many radians. */
    public static final double kToleranceRadians = UnitConversions.degreesToRadians(2.0);
  }

  /** The driver's controller, from the Driver Station's Controller panel. */
  public static final class Controls {
    private Controls() {}

    public static final int kDriverControllerPort = 0;
  }
}
