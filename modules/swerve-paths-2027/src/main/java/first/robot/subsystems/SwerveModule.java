// Pitstop training lesson: Swerve Paths (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

// Changed in 2027: package first.robot.subsystems (was frc.robot.subsystems).
package first.robot.subsystems;

import static first.robot.Constants.Drive.kDriveGearRatio;
import static first.robot.Constants.Drive.kDriveMotor;
import static first.robot.Constants.Drive.kSteerGearRatio;
import static first.robot.Constants.Drive.kSteerMotor;
import static first.robot.Constants.Drive.kWheelRadiusMeters;

// Changed in 2027: the math classes are in org.wpilib.math (was edu.wpi.first.math).
// SwerveModuleVelocity replaces SwerveModuleState, and Models replaces LinearSystemId.
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.Models;
// Changed in 2027: DCMotorSim is in org.wpilib.simulation (was edu.wpi.first.wpilibj.simulation).
import org.wpilib.simulation.DCMotorSim;

/**
 * One swerve module: a wheel that drives, mounted on a pivot that steers. The {@link Drivetrain}
 * owns four of these. It is not a subsystem itself; the drivetrain tells each one what to do.
 *
 * <p>On a real robot, the two motors would be motor controllers with encoders. Here they are WPILib
 * physics simulations ({@link DCMotorSim}), so the module behaves like real hardware: it takes time
 * to speed up and to turn.
 *
 * <p>This is the inner control loop. {@code FollowPath} decides how the robot should move; each
 * module then uses feedforward and PID to make its own wheel match.
 */
public class SwerveModule {
  /** Volts needed per meter/second of wheel speed, worked out from the motor and gearing. */
  // Kv is the motor's free speed per volt (rad/s per V). Dividing gearing by Kv x wheel radius
  // turns "this many m/s at the wheel" into "this many volts at the motor".
  // Changed in 2027: DCMotor.Kv (was DCMotor.KvRadPerSecPerVolt).
  private static final double kDriveVoltsPerMeterPerSecond =
      kDriveGearRatio / (kDriveMotor.Kv * kWheelRadiusMeters);

  // Physics models for the two motors. A motor turning a load is the same model as a jointed arm
  // without gravity. The numbers are the moment of inertia (how hard the wheel and the module are
  // to spin up) in kg*m^2, and the gear ratio.
  // Changed in 2027: Models.singleJointedArmFromPhysicalConstants (was
  // LinearSystemId.createDCMotorSystem).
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

  // Changed in 2027: SwerveModuleVelocity (was SwerveModuleState).
  private SwerveModuleVelocity desiredVelocity = new SwerveModuleVelocity();
  // The voltages setDesiredVelocity decided on; simulate() feeds them to the physics models.
  private double driveVolts = 0.0;
  private double steerVolts = 0.0;

  public SwerveModule() {
    steerPid.enableContinuousInput(-Math.PI, Math.PI);
  }

  /** The direction the wheel is pointing. */
  public Rotation2d getAngle() {
    // Changed in 2027: getAngularPosition() (was getAngularPositionRad()).
    return Rotation2d.fromRadians(steerSim.getAngularPosition());
  }

  /** The wheel's speed in meters per second. */
  // Changed in 2027: getWheelVelocity() and sim.getAngularVelocity() (were
  // getVelocityMetersPerSecond() and sim.getAngularVelocityRadPerSec()).
  public double getWheelVelocity() {
    // A wheel turning at w rad/s rolls w x r meters per second.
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
    // Changed in 2027: optimize and cosineScale return a new value, so they chain (they changed
    // the state in place in 2026).
    velocity = velocity.optimize(currentAngle).cosineScale(currentAngle);
    desiredVelocity = velocity;

    // Drive: feedforward (the volts this speed needs) plus a P correction for any speed error.
    // Steer: P only, toward the wanted angle.
    // Changed in 2027: velocity.velocity (was state.speedMetersPerSecond).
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
    // A battery gives about 12 V, so never ask for more.
    // Changed in 2027: Java's Math.clamp (was WPILib's MathUtil.clamp).
    driveSim.setInputVoltage(Math.clamp(driveVolts, -12.0, 12.0));
    steerSim.setInputVoltage(Math.clamp(steerVolts, -12.0, 12.0));
    driveSim.update(dtSeconds);
    steerSim.update(dtSeconds);
  }
}
