// Pitstop training lesson: Motor Controllers: TalonFX and SPARK MAX (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.subsystems;

import static frc.robot.Constants.Arm.kAllowedProfileErrorRotations;
import static frc.robot.Constants.Arm.kCanId;
import static frc.robot.Constants.Arm.kCos;
import static frc.robot.Constants.Arm.kCruiseVelocityRpm;
import static frc.robot.Constants.Arm.kGearing;
import static frc.robot.Constants.Arm.kLengthMeters;
import static frc.robot.Constants.Arm.kMassKg;
import static frc.robot.Constants.Arm.kMaxAccelerationRpmPerSecond;
import static frc.robot.Constants.Arm.kMaxAngleRadians;
import static frc.robot.Constants.Arm.kMinAngleRadians;
import static frc.robot.Constants.Arm.kMotor;
import static frc.robot.Constants.Arm.kMotorRotationsPerRadian;
import static frc.robot.Constants.Arm.kP;
import static frc.robot.Constants.Arm.kToleranceRadians;
import static frc.robot.Constants.Arm.kV;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.MAXMotionConfig.MAXMotionPositionMode;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * An arm driven by a NEO motor through a REV SPARK MAX motor controller.
 *
 * <p>The same idea as the TalonFX {@link Elevator}, with REV's names: a configuration sent once
 * ({@link SparkMaxConfig}), then a setpoint whenever the goal changes, and the SPARK MAX runs
 * <b>MAXMotion</b> (REV's motion profile), the feedforward and the PID itself.
 *
 * <p>Two differences from the TalonFX to watch for:
 *
 * <ul>
 *   <li>This file works in <b>motor rotations</b>, what the SPARK MAX counts, and converts radians
 *       of arm to motor rotations and back with {@code kMotorRotationsPerRadian}. (REVLib 2026
 *       could do that conversion for you with a conversion factor; see the README.)
 *   <li>Gravity on an arm depends on its angle, so the feedforward uses <b>kCos</b>: the SPARK MAX
 *       multiplies it by cos(angle), which needs the encoder to read 0 when the arm is level.
 * </ul>
 */
public class Arm extends SubsystemBase {
  // A NEO is a brushless motor; the SPARK MAX has to be told, or it won't drive it.
  private final SparkMax motor = new SparkMax(kCanId, MotorType.kBrushless);

  /** The goal angle in radians, kept here so the robot code knows when it has arrived. */
  private double goalRadians = kMinAngleRadians;

  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          kMotor,
          kGearing,
          // Moment of inertia: how hard the arm is to spin up. estimateMOI treats it as a rod.
          SingleJointedArmSim.estimateMOI(kLengthMeters, kMassKg),
          kLengthMeters,
          kMinAngleRadians,
          kMaxAngleRadians,
          true, // simulate gravity
          kMinAngleRadians); // start hanging at the lowest angle

  // REV's simulated SPARK MAX: it runs the controller's firmware (MAXMotion, PID, feedforward)
  // against the motor model, so the closed loop works in simulation like on the robot.
  private final SparkMaxSim motorSim = new SparkMaxSim(motor, kMotor);

  private final NetworkTable table = NetworkTableInstance.getDefault().getTable("Arm");
  private final DoublePublisher anglePublisher = table.getDoubleTopic("AngleDegrees").publish();
  private final DoublePublisher setpointPublisher =
      table.getDoubleTopic("SetpointDegrees").publish();
  private final DoublePublisher goalPublisher = table.getDoubleTopic("GoalDegrees").publish();
  private final DoublePublisher voltsPublisher = table.getDoubleTopic("Volts").publish();

  public Arm() {
    SparkMaxConfig config = new SparkMaxConfig();
    config.idleMode(IdleMode.kBrake);
    // The closed loop reads the NEO's built-in encoder, in motor rotations.
    config.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder).p(kP);
    // kCos: volts to hold the arm level, scaled by cos(angle). kCosRatio turns encoder units
    // (motor rotations) into arm rotations for that cosine. kV: volts per motor RPM.
    // Older REVLib (2025) had no gravity feedforward setting; robot code passed one with every
    // setpoint instead.
    config.closedLoop.feedForward.kCos(kCos).kCosRatio(1.0 / kGearing).kV(kV);
    // MAXMotion's limits, in motor RPM and RPM per second.
    // Older REVLib (2025) called this maxVelocity().
    // Trapezoidal: speed up, cruise, slow down, like WPILib's TrapezoidProfile.
    config
        .closedLoop
        .maxMotion
        .cruiseVelocity(kCruiseVelocityRpm)
        .maxAcceleration(kMaxAccelerationRpmPerSecond)
        .positionMode(MAXMotionPositionMode.kMAXMotionTrapezoidal)
        .allowedProfileError(kAllowedProfileErrorRotations);
    // Reset the SPARK MAX's other settings to safe defaults first, and don't save to its flash:
    // this code sends the whole configuration every time the robot starts.
    // Older REVLib (2025) had these as SparkBase.ResetMode and SparkBase.PersistMode.
    motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    // The arm starts hanging at its lowest angle. Tell the encoder so, which makes 0 rotations
    // "level", the angle kCos expects.
    double startRotations = kMinAngleRadians * kMotorRotationsPerRadian;
    motor.getEncoder().setPosition(startRotations);
    motorSim.setPosition(startRotations);
  }

  /** The arm's angle from horizontal, in radians (up is positive). */
  public double getAngleRadians() {
    return motor.getEncoder().getPosition() / kMotorRotationsPerRadian;
  }

  /** Whether the arm has reached its goal angle. */
  public boolean atGoal() {
    return Math.abs(getAngleRadians() - goalRadians) < kToleranceRadians;
  }

  /** A command that turns to {@code degrees} and finishes when it gets there. */
  public Command moveTo(double degrees) {
    double goal =
        MathUtil.clamp(Units.degreesToRadians(degrees), kMinAngleRadians, kMaxAngleRadians);
    return runOnce(() -> setGoal(goal))
        .andThen(Commands.waitUntil(this::atGoal))
        .withName("Arm to " + degrees + " deg");
  }

  private void setGoal(double radians) {
    goalRadians = radians;
    // Older REVLib (2025) called this setReference().
    motor
        .getClosedLoopController()
        .setSetpoint(radians * kMotorRotationsPerRadian, ControlType.kMAXMotionPositionControl);
  }

  @Override
  public void periodic() {
    if (DriverStation.isDisabled()) {
      // As in Elevator: while disabled, "stay here" is the goal.
      setGoal(getAngleRadians());
    }
    anglePublisher.set(Units.radiansToDegrees(getAngleRadians()));
    // Where MAXMotion's plan says to be right now, in motor rotations.
    double setpointRotations = motor.getClosedLoopController().getMAXMotionSetpointPosition();
    setpointPublisher.set(Units.radiansToDegrees(setpointRotations / kMotorRotationsPerRadian));
    goalPublisher.set(Units.radiansToDegrees(goalRadians));
    // Applied output is a fraction of the battery voltage, -1 to 1.
    voltsPublisher.set(motor.getAppliedOutput() * 12.0);
  }

  /** Simulation only: run the simulated SPARK MAX and the arm physics together. */
  @Override
  public void simulationPeriodic() {
    // The arm moves with the voltage the SPARK MAX puts out...
    sim.setInputVoltage(motorSim.getAppliedOutput() * 12.0);
    sim.update(TimedRobot.kDefaultPeriod);
    // ...and the SPARK MAX's firmware takes one step, told how fast the motor now spins (RPM).
    double motorRpm =
        Units.radiansPerSecondToRotationsPerMinute(sim.getVelocityRadPerSec() * kGearing);
    motorSim.iterate(motorRpm, 12.0, TimedRobot.kDefaultPeriod);
  }
}
