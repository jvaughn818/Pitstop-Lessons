// Pitstop training lesson: Vision: AprilTags and Pose Estimation (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.subsystems;

import static frc.robot.Constants.Drive.kDriveGearRatio;
import static frc.robot.Constants.Drive.kDriveMotor;
import static frc.robot.Constants.Drive.kSteerGearRatio;
import static frc.robot.Constants.Drive.kSteerMotor;
import static frc.robot.Constants.Drive.kWheelRadiusMeters;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/**
 * One swerve module: a wheel that drives, mounted on a pivot that steers.
 *
 * <p>On a real robot, the two motors would be motor controllers (a TalonFX or SparkMax) with
 * encoders. Here they are WPILib physics simulations ({@link DCMotorSim}), so the module behaves
 * like real hardware: it takes time to speed up and to turn.
 *
 * <p>Not a subsystem: the {@link Drivetrain} owns four of these and is the subsystem commands use.
 * Unchanged from the Swerve Drive lesson. Note that the wheel's position here is what it
 * <i>turned</i>, not how far the robot <i>moved</i>; that gap is the slip vision corrects.
 */
public class SwerveModule {
  /** Volts needed per meter/second of wheel speed, worked out from the motor and gearing. */
  private static final double kDriveVoltsPerMeterPerSecond =
      kDriveGearRatio / (kDriveMotor.KvRadPerSecPerVolt * kWheelRadiusMeters);

  // Physics models for the two motors. The numbers are the moment of inertia (how hard the wheel
  // and the module are to spin up) in kg*m^2, and the gear ratio.
  private final DCMotorSim driveSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(kDriveMotor, 0.025, kDriveGearRatio), kDriveMotor);
  private final DCMotorSim steerSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(kSteerMotor, 0.004, kSteerGearRatio), kSteerMotor);

  // Feedback controllers. Drive: volts per (m/s) of speed error. Steer: volts per radian of angle
  // error. Steering wraps around, so -180 and +180 degrees are the same angle.
  private final PIDController drivePid = new PIDController(1.0, 0.0, 0.0);
  private final PIDController steerPid = new PIDController(8.0, 0.0, 0.0);

  private SwerveModuleState desiredState = new SwerveModuleState();
  private double driveVolts = 0.0;
  private double steerVolts = 0.0;

  public SwerveModule() {
    // Tells the steering PID that -pi and +pi radians are the same angle, so it turns the short
    // way round.
    steerPid.enableContinuousInput(-Math.PI, Math.PI);
  }

  /** The direction the wheel is pointing. */
  public Rotation2d getAngle() {
    return Rotation2d.fromRadians(steerSim.getAngularPositionRad());
  }

  /** The wheel's speed in meters per second. */
  public double getVelocityMetersPerSecond() {
    // Radians per second times the wheel's radius is how fast its edge moves along the carpet.
    return driveSim.getAngularVelocityRadPerSec() * kWheelRadiusMeters;
  }

  /** What the module is actually doing: its speed and direction. */
  public SwerveModuleState getState() {
    return new SwerveModuleState(getVelocityMetersPerSecond(), getAngle());
  }

  /** How far the wheel has rolled and which way it points. Odometry uses this. */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
        driveSim.getAngularPositionRad() * kWheelRadiusMeters, getAngle());
  }

  /** What we asked the module to do. */
  public SwerveModuleState getDesiredState() {
    return desiredState;
  }

  /** Ask the module for a speed and direction. */
  public void setDesiredState(SwerveModuleState state) {
    Rotation2d currentAngle = getAngle();
    // Never turn the wheel more than 90 degrees: drive backwards instead.
    state.optimize(currentAngle);
    // Slow down while the wheel is still turning toward the new direction.
    state.cosineScale(currentAngle);
    desiredState = state;

    // Feedforward (the volts the model says this speed needs) plus PID to fix what it misses.
    driveVolts =
        kDriveVoltsPerMeterPerSecond * state.speedMetersPerSecond
            + drivePid.calculate(getVelocityMetersPerSecond(), state.speedMetersPerSecond);
    steerVolts = steerPid.calculate(currentAngle.getRadians(), state.angle.getRadians());
  }

  /** Stop the wheel and leave it pointing where it is. */
  public void stop() {
    setDesiredState(new SwerveModuleState(0.0, getAngle()));
  }

  /** Advance the physics simulation by one loop. Only used in simulation. */
  public void simulate(double dtSeconds) {
    // A real battery gives at most about 12 V, so the simulation can't ask for more.
    driveSim.setInputVoltage(MathUtil.clamp(driveVolts, -12.0, 12.0));
    steerSim.setInputVoltage(MathUtil.clamp(steerVolts, -12.0, 12.0));
    driveSim.update(dtSeconds);
    steerSim.update(dtSeconds);
  }
}
