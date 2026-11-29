// Pitstop training lesson: Swerve Drive (2026)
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
 * <p>The {@link Drivetrain} owns four of these and gives each one a {@link SwerveModuleState} (a
 * wheel speed and a direction) every loop. The module runs two small control loops to get there:
 * one sets the drive motor's speed, the other turns the steer motor to the right angle. It is not
 * a subsystem itself; only the drivetrain is.
 *
 * <p>On a real robot, the two motors would be motor controllers (a TalonFX or SparkMax) with
 * encoders. Here they are WPILib physics simulations ({@link DCMotorSim}), so the module behaves
 * like real hardware: it takes time to speed up and to turn.
 */
public class SwerveModule {
  /** Volts needed per meter/second of wheel speed, worked out from the motor and gearing. */
  // This is the drive feedforward (kV). A motor spins about Kv rad/s per volt with no load;
  // the gearing and wheel radius turn that into meters per second of wheel speed.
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
  // TRY IT: change 8.0 to 1.0 (slow, lazy steering) or 30.0 (fast, may overshoot and wobble) and
  // watch the red and blue module arrows in AdvantageScope's Swerve tab.
  private final PIDController steerPid = new PIDController(8.0, 0.0, 0.0);

  private SwerveModuleState desiredState = new SwerveModuleState();
  private double driveVolts = 0.0;
  private double steerVolts = 0.0;

  public SwerveModule() {
    // Without this, going from 170 deg to -170 deg would turn the long way round (340 deg). With
    // it, the PID knows the short way is 20 deg.
    steerPid.enableContinuousInput(-Math.PI, Math.PI);
  }

  /** The direction the wheel is pointing. */
  public Rotation2d getAngle() {
    return Rotation2d.fromRadians(steerSim.getAngularPositionRad());
  }

  /** The wheel's speed in meters per second. */
  public double getVelocityMetersPerSecond() {
    // Radians per second times the wheel radius is meters per second at the tread.
    return driveSim.getAngularVelocityRadPerSec() * kWheelRadiusMeters;
  }

  /** What the module is actually doing: its speed and direction. */
  public SwerveModuleState getState() {
    return new SwerveModuleState(getVelocityMetersPerSecond(), getAngle());
  }

  /** How far the wheel has rolled and which way it points. Odometry uses this. */
  public SwerveModulePosition getPosition() {
    // Total radians turned times the radius is total meters rolled.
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
    // A wheel pointing at 0 deg asked for 170 deg can instead point at -10 deg and spin
    // backwards: the same motion, with a 10 deg turn instead of 170.
    state.optimize(currentAngle);
    // Slow down while the wheel is still turning toward the new direction.
    // The speed is multiplied by cos(angle error): full speed when lined up, zero when 90 deg off,
    // so a wheel that hasn't turned yet doesn't push the robot the wrong way.
    state.cosineScale(currentAngle);
    desiredState = state;

    // Drive: feedforward gives the volts this speed needs; the PID adds a little to fix the error.
    driveVolts =
        kDriveVoltsPerMeterPerSecond * state.speedMetersPerSecond
            + drivePid.calculate(getVelocityMetersPerSecond(), state.speedMetersPerSecond);
    // Steer: PID alone. Holding an angle takes no voltage, so there is no feedforward here.
    steerVolts = steerPid.calculate(currentAngle.getRadians(), state.angle.getRadians());
  }

  /** Stop the wheel and leave it pointing where it is. */
  public void stop() {
    setDesiredState(new SwerveModuleState(0.0, getAngle()));
  }

  /** Advance the physics simulation by one loop. Only used in simulation. */
  public void simulate(double dtSeconds) {
    // A real motor can't get more than the battery's 12 volts, so the simulation doesn't either.
    driveSim.setInputVoltage(MathUtil.clamp(driveVolts, -12.0, 12.0));
    steerSim.setInputVoltage(MathUtil.clamp(steerVolts, -12.0, 12.0));
    driveSim.update(dtSeconds);
    steerSim.update(dtSeconds);
  }
}
