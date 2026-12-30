// Pitstop training lesson: Motor Controllers: TalonFX and SPARK MAX (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Elevator.kAccelerationRotationsPerSecondSquared;
import static first.robot.Constants.Elevator.kCanId;
import static first.robot.Constants.Elevator.kCarriageMassKg;
import static first.robot.Constants.Elevator.kCruiseRotationsPerSecond;
import static first.robot.Constants.Elevator.kDrumRadiusMeters;
import static first.robot.Constants.Elevator.kG;
import static first.robot.Constants.Elevator.kGearing;
import static first.robot.Constants.Elevator.kMaxHeightMeters;
import static first.robot.Constants.Elevator.kMetersPerDrumRotation;
import static first.robot.Constants.Elevator.kMinHeightMeters;
import static first.robot.Constants.Elevator.kMotor;
import static first.robot.Constants.Elevator.kP;
import static first.robot.Constants.Elevator.kToleranceMeters;
import static first.robot.Constants.Elevator.kV;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.TimedRobot;
// Changed in 2027: a CAN device names the bus it's wired to, a CANPort (SystemCore has several).
// 2026's TalonFX(id) assumed the roboRIO's one bus.
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.telemetry.Telemetry;

/**
 * An elevator driven by a Kraken X60 through a CTRE TalonFX motor controller.
 *
 * <p>In the Mechanisms lesson the roboRIO ran the motion profile, the feedforward and the PID
 * every 20 ms, and sent the motor a voltage. Here the <b>TalonFX runs all of that itself</b>, at
 * 1000 times a second, and the robot code only says where to go: "Motion Magic to 4.4 drum
 * rotations". That's how most competition robots drive their mechanisms.
 *
 * <ul>
 *   <li>The <b>configuration</b> ({@link TalonFXConfiguration}) is sent once at startup: the gear
 *       ratio, the gains, the Motion Magic limits, brake mode.
 *   <li>A <b>control request</b> ({@link MotionMagicVoltage}) is sent whenever the goal changes.
 *   <li><b>Status signals</b> ({@code getPosition()}, {@code getMotorVoltage()}, ...) read back
 *       what the TalonFX measured.
 * </ul>
 */
public class Elevator extends SubsystemBase {
  // Changed in 2027: TalonFX(id, CANBus) (was TalonFX(id), or TalonFX(id, "canbus name")).
  private final TalonFX motor = new TalonFX(kCanId, new CANBus(CANPort.CAN_S0));

  // One request object, reused: change its position and send it again. Slot 0 holds the gains.
  private final MotionMagicVoltage request = new MotionMagicVoltage(0).withSlot(0);

  /** The goal height, kept here so the robot code knows when it has arrived. */
  private double goalMeters = kMinHeightMeters;

  // The physics model standing in for the real gearbox and carriage. In simulation it moves the
  // carriage with whatever voltage the (simulated) TalonFX puts out.
  private final ElevatorSim sim =
      new ElevatorSim(
          kMotor,
          kGearing,
          kCarriageMassKg,
          kDrumRadiusMeters,
          kMinHeightMeters,
          kMaxHeightMeters,
          true, // simulate gravity
          kMinHeightMeters); // start at the bottom

  public Elevator() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    // Brake: when the motor isn't driven it resists turning, so the carriage doesn't fall fast.
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    // The TalonFX counts motor (rotor) turns. With this ratio it reports, and is commanded in,
    // turns of the drum instead: every position and velocity below is in drum rotations.
    config.Feedback.SensorToMechanismRatio = kGearing;
    // The same three ideas as Mechanisms, now living in the controller. Elevator_Static means
    // kG is added all the time, because gravity pulls the carriage the same at any height.
    config.Slot0.kP = kP;
    config.Slot0.kV = kV;
    config.Slot0.kG = kG;
    config.Slot0.GravityType = GravityTypeValue.Elevator_Static;
    // Motion Magic is CTRE's motion profile: speed up, cruise, slow down, within these limits.
    config.MotionMagic.MotionMagicCruiseVelocity = kCruiseRotationsPerSecond;
    config.MotionMagic.MotionMagicAcceleration = kAccelerationRotationsPerSecondSquared;
    // Sends the whole configuration over CAN. On a real robot, check the result (a StatusCode):
    // a TalonFX that missed its configuration runs with the wrong gains.
    motor.getConfigurator().apply(config);
    // NetworkTables normally skips a value that hasn't changed, so a value that holds still
    // arrives as far-apart points and AdvantageScope draws a slow ramp between them.
    // keepDuplicates() sends every loop's value, so the graphs show steps.
    Telemetry.keepDuplicates("Elevator/Height");
    Telemetry.keepDuplicates("Elevator/Setpoint");
    Telemetry.keepDuplicates("Elevator/Goal");
    Telemetry.keepDuplicates("Elevator/Volts");
  }

  /** How high the carriage is, in meters. */
  public double getHeightMeters() {
    // getPosition() is a StatusSignal: a value the TalonFX sends back over CAN, here in drum
    // rotations (because of SensorToMechanismRatio). getValueAsDouble() takes the latest one.
    return motor.getPosition().getValueAsDouble() * kMetersPerDrumRotation;
  }

  /** Whether the elevator has reached its goal height. */
  public boolean atGoal() {
    return Math.abs(getHeightMeters() - goalMeters) < kToleranceMeters;
  }

  /**
   * A command that moves to {@code meters} and finishes when it gets there.
   *
   * <p>{@code runOnce} sends the TalonFX its new goal and ends straight away; the TalonFX then
   * drives there by itself. {@code andThen(waitUntil(...))} keeps the command going until the
   * carriage arrives, so a {@code sequence} waits for it before moving on.
   */
  public Command moveTo(double meters) {
    // Never ask for a height the elevator can't reach.
    double goal = Math.clamp(meters, kMinHeightMeters, kMaxHeightMeters);
    return runOnce(() -> setGoal(goal))
        .andThen(Commands.waitUntil(this::atGoal))
        .withName("Elevator to " + goal + " m");
  }

  private void setGoal(double meters) {
    goalMeters = meters;
    // Motion Magic plans the move on the TalonFX, from wherever the carriage is now.
    motor.setControl(request.withPosition(meters / kMetersPerDrumRotation));
  }

  /** Every 20 ms: keep the goal sensible while disabled, and publish what the TalonFX reports. */
  @Override
  public void periodic() {
    if (RobotState.isDisabled()) {
      // Disabled: the TalonFX turns its output off by itself. Make "stay here" the goal, so
      // enabling again doesn't fling the carriage back to an old goal.
      setGoal(getHeightMeters());
    }
    // getClosedLoopReference() is where Motion Magic's plan says to be right now (drum rotations).
    Telemetry.log("Elevator/Height", getHeightMeters());
    Telemetry.log(
        "Elevator/Setpoint",
        motor.getClosedLoopReference().getValueAsDouble() * kMetersPerDrumRotation);
    Telemetry.log("Elevator/Goal", goalMeters);
    Telemetry.log("Elevator/Volts", motor.getMotorVoltage().getValueAsDouble());
  }

  /**
   * Simulation only: the TalonFX's simulated firmware has worked out a motor voltage; feed it to
   * the physics model, then tell the TalonFX how far its rotor turned.
   */
  @Override
  public void simulationPeriodic() {
    TalonFXSimState simState = motor.getSimState();
    // A full battery. (A real TalonFX measures this itself.)
    simState.setSupplyVoltage(12.0);
    sim.setInputVoltage(simState.getMotorVoltage());
    sim.update(TimedRobot.DEFAULT_PERIOD);
    // The rotor is what the TalonFX really measures, so convert carriage height back into motor
    // turns: meters -> drum rotations -> rotor rotations.
    simState.setRawRotorPosition(sim.getPosition() / kMetersPerDrumRotation * kGearing);
    simState.setRotorVelocity(sim.getVelocity() / kMetersPerDrumRotation * kGearing);
  }
}
