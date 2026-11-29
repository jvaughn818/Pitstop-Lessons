// Pitstop training lesson: Vision: AprilTags and Pose Estimation (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Drive.kDriveGearRatio;
import static first.robot.Constants.Drive.kDriveMotor;
import static first.robot.Constants.Drive.kSteerGearRatio;
import static first.robot.Constants.Drive.kSteerMotor;
import static first.robot.Constants.Drive.kWheelRadiusMeters;

// Changed in 2027: math classes are in org.wpilib.math.* (was edu.wpi.first.math.*), and
// DCMotorSim is in org.wpilib.simulation (was edu.wpi.first.wpilibj.simulation). No MathUtil
// import: Java's own Math.clamp does the job.
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
// Changed in 2027: SwerveModuleVelocity (was SwerveModuleState).
import org.wpilib.math.kinematics.SwerveModuleVelocity;
// Changed in 2027: Models (was LinearSystemId).
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

/**
 * One swerve module: a wheel that drives, mounted on a pivot that steers.
 *
 * <p>On a real robot, the two motors would be motor controllers with encoders. Here they are WPILib
 * physics simulations ({@link DCMotorSim}), so the module behaves like real hardware: it takes time
 * to speed up and to turn.
 *
 * <p>Not a subsystem: the {@link Drivetrain} owns four of these and is the subsystem commands use.
 * Unchanged from the Swerve Drive lesson. Note that the wheel's position here is what it
 * <i>turned</i>, not how far the robot <i>moved</i>; that gap is the slip vision corrects.
 */
public class SwerveModule {
  /** Volts needed per meter/second of wheel speed, worked out from the motor and gearing. */
  // Changed in 2027: DCMotor.Kv (was DCMotor.KvRadPerSecPerVolt).
  private static final double kDriveVoltsPerMeterPerSecond =
      kDriveGearRatio / (kDriveMotor.Kv * kWheelRadiusMeters);

  // Physics models for the two motors. A motor turning a load is the same model as a jointed arm
  // without gravity. The numbers are the moment of inertia (how hard the wheel and the module are
  // to spin up) in kg*m^2, and the gear ratio.
  // Changed in 2027: Models.singleJointedArmFromPhysicalConstants() (was
  // LinearSystemId.createDCMotorSystem()).
  private final DCMotorSim driveSim =
      new DCMotorSim(
          Models.singleJointedArmFromPhysicalConstants(kDriveMotor, 0.025, kDriveGearRatio),
          kDriveMotor);
  private final DCMotorSim steerSim =
      new DCMotorSim(
          Models.singleJointedArmFromPhysicalConstants(kSteerMotor, 0.004, kSteerGearRatio),
          kSteerMotor);

  // Feedback controllers. Drive: volts per (m/s) of speed error. Steer: volts per radian of angle
  // error. Steering wraps around, so -180 and +180 degrees are the same angle.
  private final PIDController drivePid = new PIDController(1.0, 0.0, 0.0);
  private final PIDController steerPid = new PIDController(8.0, 0.0, 0.0);

  // Changed in 2027: desiredVelocity, a SwerveModuleVelocity (was desiredState, a
  // SwerveModuleState).
  private SwerveModuleVelocity desiredVelocity = new SwerveModuleVelocity();
  private double driveVolts = 0.0;
  private double steerVolts = 0.0;

  public SwerveModule() {
    // Tells the steering PID that -pi and +pi radians are the same angle, so it turns the short
    // way round.
    steerPid.enableContinuousInput(-Math.PI, Math.PI);
  }

  /** The direction the wheel is pointing. */
  public Rotation2d getAngle() {
    // Changed in 2027: getAngularPosition() (was getAngularPositionRad()). Still radians.
    return Rotation2d.fromRadians(steerSim.getAngularPosition());
  }

  /** The wheel's speed in meters per second. */
  // Changed in 2027: getWheelVelocity() (was getVelocityMetersPerSecond()).
  public double getWheelVelocity() {
    // Radians per second times the wheel's radius is how fast its edge moves along the carpet.
    // Changed in 2027: getAngularVelocity() (was getAngularVelocityRadPerSec()).
    return driveSim.getAngularVelocity() * kWheelRadiusMeters;
  }

  /** What the module is actually doing: its speed and direction. */
  // Changed in 2027: getVelocity() returns a SwerveModuleVelocity (was getState(), a
  // SwerveModuleState).
  public SwerveModuleVelocity getVelocity() {
    return new SwerveModuleVelocity(getWheelVelocity(), getAngle());
  }

  /** How far the wheel has rolled and which way it points. Odometry uses this. */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(driveSim.getAngularPosition() * kWheelRadiusMeters, getAngle());
  }

  /** What we asked the module to do. */
  // Changed in 2027: getDesiredVelocity() (was getDesiredState()).
  public SwerveModuleVelocity getDesiredVelocity() {
    return desiredVelocity;
  }

  /** Ask the module for a speed and direction. */
  // Changed in 2027: setDesiredVelocity(SwerveModuleVelocity) (was
  // setDesiredState(SwerveModuleState)).
  public void setDesiredVelocity(SwerveModuleVelocity velocity) {
    Rotation2d currentAngle = getAngle();
    // Never turn the wheel more than 90 degrees: drive backwards instead. Then slow down while
    // the wheel is still turning toward the new direction.
    // Changed in 2027: optimize() and cosineScale() return a new value to chain (they changed
    // the state in place).
    velocity = velocity.optimize(currentAngle).cosineScale(currentAngle);
    desiredVelocity = velocity;

    // Feedforward (the volts the model says this speed needs) plus PID to fix what it misses.
    // Changed in 2027: the .velocity field (was .speedMetersPerSecond).
    driveVolts =
        kDriveVoltsPerMeterPerSecond * velocity.velocity
            + drivePid.calculate(getWheelVelocity(), velocity.velocity);
    steerVolts = steerPid.calculate(currentAngle.getRadians(), velocity.angle.getRadians());
  }

  /** Stop the wheel and leave it pointing where it is. */
  public void stop() {
    setDesiredVelocity(new SwerveModuleVelocity(0.0, getAngle()));
  }

  /** Advance the physics simulation by one loop. Only used in simulation. */
  public void simulate(double dtSeconds) {
    // A real battery gives at most about 12 V, so the simulation can't ask for more.
    // Changed in 2027: Java's Math.clamp (was WPILib's MathUtil.clamp).
    driveSim.setInputVoltage(Math.clamp(driveVolts, -12.0, 12.0));
    steerSim.setInputVoltage(Math.clamp(steerVolts, -12.0, 12.0));
    driveSim.update(dtSeconds);
    steerSim.update(dtSeconds);
  }
}
