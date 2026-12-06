// Pitstop training lesson: Swerve Drive with Commands v3 (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.mechanisms;

import static first.robot.Constants.Drive.kDriveGearRatio;
import static first.robot.Constants.Drive.kDriveMotor;
import static first.robot.Constants.Drive.kSteerGearRatio;
import static first.robot.Constants.Drive.kSteerMotor;
import static first.robot.Constants.Drive.kWheelRadiusMeters;

// Changed in 2027: the math library is org.wpilib.math (was edu.wpi.first.math), and the
// simulation classes are in org.wpilib.simulation (was edu.wpi.first.wpilibj.simulation).
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
// Changed in 2027: SwerveModuleVelocity (was SwerveModuleState).
import org.wpilib.math.kinematics.SwerveModuleVelocity;
// Changed in 2027: motor models come from Models (was LinearSystemId).
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

/**
 * One swerve module: a wheel that drives, mounted on a pivot that steers.
 *
 * <p>The {@link Drivetrain} owns four of these and gives each one a {@link SwerveModuleVelocity}
 * (a wheel speed and a direction, often called a "module state") every loop. The module runs two
 * small control loops to get there: one sets the drive motor's speed, the other turns the steer
 * motor to the right angle. It is not a subsystem itself; only the drivetrain is.
 *
 * <p>On a real robot, the two motors would be motor controllers with encoders. Here they are WPILib
 * physics simulations ({@link DCMotorSim}), so the module behaves like real hardware: it takes time
 * to speed up and to turn.
 */
public class SwerveModule {
  /** Volts needed per meter/second of wheel speed, worked out from the motor and gearing. */
  // This is the drive feedforward (kV). A motor spins about Kv rad/s per volt with no load;
  // the gearing and wheel radius turn that into meters per second of wheel speed.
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
  // TRY IT: change 8.0 to 1.0 (slow, lazy steering) or 30.0 (fast, may overshoot and wobble) and
  // watch the red and blue module arrows in AdvantageScope's Swerve tab.
  private final PIDController steerPid = new PIDController(8.0, 0.0, 0.0);

  // Changed in 2027: desiredVelocity, a SwerveModuleVelocity (was desiredState, a
  // SwerveModuleState).
  private SwerveModuleVelocity desiredVelocity = new SwerveModuleVelocity();
  private double driveVolts = 0.0;
  private double steerVolts = 0.0;

  public SwerveModule() {
    // Without this, going from 170 deg to -170 deg would turn the long way round (340 deg). With
    // it, the PID knows the short way is 20 deg.
    steerPid.enableContinuousInput(-Math.PI, Math.PI);
  }

  /** The direction the wheel is pointing. */
  public Rotation2d getAngle() {
    // Changed in 2027: getAngularPosition(), still in radians (was getAngularPositionRad()).
    return Rotation2d.fromRadians(steerSim.getAngularPosition());
  }

  /** The wheel's speed in meters per second. */
  // Changed in 2027: getWheelVelocity() (was getVelocityMetersPerSecond()).
  public double getWheelVelocity() {
    // Radians per second times the wheel radius is meters per second at the tread.
    // Changed in 2027: getAngularVelocity(), still in rad/s (was getAngularVelocityRadPerSec()).
    return driveSim.getAngularVelocity() * kWheelRadiusMeters;
  }

  /** What the module is actually doing: its speed and direction. */
  // Changed in 2027: getVelocity() returns a SwerveModuleVelocity (was getState() returning a
  // SwerveModuleState).
  public SwerveModuleVelocity getVelocity() {
    return new SwerveModuleVelocity(getWheelVelocity(), getAngle());
  }

  /** How far the wheel has rolled and which way it points. Odometry uses this. */
  public SwerveModulePosition getPosition() {
    // Total radians turned times the radius is total meters rolled.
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
    //   optimize: a wheel pointing at 0 deg asked for 170 deg can instead point at -10 deg and
    //     spin backwards: the same motion, with a 10 deg turn instead of 170.
    //   cosineScale: the speed is multiplied by cos(angle error): full speed when lined up, zero
    //     when 90 deg off, so a wheel that hasn't turned yet doesn't push the robot the wrong way.
    // Changed in 2027: optimize() and cosineScale() return a new value you chain and keep (in
    // 2026 they changed the state in place).
    velocity = velocity.optimize(currentAngle).cosineScale(currentAngle);
    desiredVelocity = velocity;

    // Drive: feedforward gives the volts this speed needs; the PID adds a little to fix the error.
    // Changed in 2027: the wheel speed field is velocity (was speedMetersPerSecond).
    driveVolts =
        kDriveVoltsPerMeterPerSecond * velocity.velocity
            + drivePid.calculate(getWheelVelocity(), velocity.velocity);
    // Steer: PID alone. Holding an angle takes no voltage, so there is no feedforward here.
    steerVolts = steerPid.calculate(currentAngle.getRadians(), velocity.angle.getRadians());
  }

  /** Stop the wheel and leave it pointing where it is. */
  public void stop() {
    setDesiredVelocity(new SwerveModuleVelocity(0.0, getAngle()));
  }

  /** Advance the physics simulation by one loop. Only used in simulation. */
  public void simulate(double dtSeconds) {
    // A real motor can't get more than the battery's 12 volts, so the simulation doesn't either.
    // Changed in 2027: Java's own Math.clamp (was WPILib's MathUtil.clamp).
    driveSim.setInputVoltage(Math.clamp(driveVolts, -12.0, 12.0));
    steerSim.setInputVoltage(Math.clamp(steerVolts, -12.0, 12.0));
    driveSim.update(dtSeconds);
    steerSim.update(dtSeconds);
  }
}
