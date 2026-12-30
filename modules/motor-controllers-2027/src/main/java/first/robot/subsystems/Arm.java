// Pitstop training lesson: Motor Controllers: TalonFX and SPARK MAX (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Arm.kAllowedProfileErrorRotations;
import static first.robot.Constants.Arm.kCanId;
import static first.robot.Constants.Arm.kCos;
import static first.robot.Constants.Arm.kCruiseVelocityRpm;
import static first.robot.Constants.Arm.kGearing;
import static first.robot.Constants.Arm.kLengthMeters;
import static first.robot.Constants.Arm.kMassKg;
import static first.robot.Constants.Arm.kMaxAccelerationRpmPerSecond;
import static first.robot.Constants.Arm.kMaxAngleRadians;
import static first.robot.Constants.Arm.kMinAngleRadians;
import static first.robot.Constants.Arm.kMotor;
import static first.robot.Constants.Arm.kMotorRotationsPerRadian;
import static first.robot.Constants.Arm.kP;
import static first.robot.Constants.Arm.kToleranceRadians;
import static first.robot.Constants.Arm.kV;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.MAXMotionConfig.MAXMotionPositionMode;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.TimedRobot;
// Changed in 2027: a CAN device names the bus it's wired to, a CANPort (SystemCore has several).
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.telemetry.Telemetry;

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
 *   <li>REVLib 2027 counts in <b>motor rotations</b> (no conversion factors), so this file
 *       converts radians of arm to motor rotations and back with {@code kMotorRotationsPerRadian}.
 *   <li>Gravity on an arm depends on its angle, so the feedforward uses <b>kCos</b>: the SPARK MAX
 *       multiplies it by cos(angle), which needs the encoder to read 0 when the arm is level.
 * </ul>
 */
public class Arm extends SubsystemBase {
  // A NEO is a brushless motor; the SPARK MAX has to be told, or it won't drive it.
  // Changed in 2027: SparkMax(CANPort, id, type) (was SparkMax(id, type)).
  private final SparkMax motor = new SparkMax(CANPort.CAN_S0, kCanId, MotorType.kBrushless);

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
    // Changed in REVLib 2027 Beta 1: the simulated encoder has its own sim object (was
    // motorSim.setPosition()).
    motorSim.getRelativeEncoderSim().setPosition(startRotations);
    // NetworkTables normally skips a value that hasn't changed, so a value that holds still
    // arrives as far-apart points and AdvantageScope draws a slow ramp between them.
    // keepDuplicates() sends every loop's value, so the graphs show steps.
    Telemetry.keepDuplicates("Arm/AngleDegrees");
    Telemetry.keepDuplicates("Arm/SetpointDegrees");
    Telemetry.keepDuplicates("Arm/GoalDegrees");
    Telemetry.keepDuplicates("Arm/Volts");
  }

  /** The arm's angle from horizontal, in radians (up is positive). */
  public double getAngleRadians() {
    // REVLib 2027 returns readings as a Signal; get() reads its latest value. (Older REVLib
    // returned a plain double.)
    return motor.getEncoder().getPosition().get() / kMotorRotationsPerRadian;
  }

  /** Whether the arm has reached its goal angle. */
  public boolean atGoal() {
    return Math.abs(getAngleRadians() - goalRadians) < kToleranceRadians;
  }

  /** A command that turns to {@code degrees} and finishes when it gets there. */
  public Command moveTo(double degrees) {
    double goal = Math.clamp(UnitConversions.degreesToRadians(degrees), kMinAngleRadians, kMaxAngleRadians);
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
    if (RobotState.isDisabled()) {
      // As in Elevator: while disabled, "stay here" is the goal.
      setGoal(getAngleRadians());
    }
    Telemetry.log("Arm/AngleDegrees", UnitConversions.radiansToDegrees(getAngleRadians()));
    // Where MAXMotion's plan says to be right now, in motor rotations.
    double setpointRotations =
        motor.getClosedLoopController().getMAXMotionSetpointPosition().get();
    Telemetry.log(
        "Arm/SetpointDegrees",
        UnitConversions.radiansToDegrees(setpointRotations / kMotorRotationsPerRadian));
    Telemetry.log("Arm/GoalDegrees", UnitConversions.radiansToDegrees(goalRadians));
    // Applied output is a fraction of the battery voltage, -1 to 1.
    Telemetry.log("Arm/Volts", motor.getAppliedOutput().get() * 12.0);
  }

  /** Simulation only: run the simulated SPARK MAX and the arm physics together. */
  @Override
  public void simulationPeriodic() {
    // The SPARK MAX's firmware takes one step, told how fast the motor spins and where it is,
    // and hands back the voltage it puts out...
    // Changed in REVLib 2027 Beta 1: iterate() takes the motor's speed and position as units and
    // returns that voltage (it took RPM, the battery voltage and the loop time, and the voltage
    // came from getAppliedOutput()).
    double volts =
        motorSim
            .iterate(
                RadiansPerSecond.of(sim.getVelocity() * kGearing),
                Radians.of(sim.getAngle() * kGearing))
            .in(Volts);
    // ...and the arm moves with that voltage.
    sim.setInputVoltage(volts);
    sim.update(TimedRobot.DEFAULT_PERIOD);
  }
}
