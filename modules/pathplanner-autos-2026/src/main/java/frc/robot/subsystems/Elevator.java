// Pitstop training lesson: PathPlanner Autos (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.subsystems;

import static frc.robot.Constants.Elevator.kCarriageMassKg;
import static frc.robot.Constants.Elevator.kDrumRadiusMeters;
import static frc.robot.Constants.Elevator.kG;
import static frc.robot.Constants.Elevator.kGearing;
import static frc.robot.Constants.Elevator.kMaxAccelerationMetersPerSecondSquared;
import static frc.robot.Constants.Elevator.kMaxHeightMeters;
import static frc.robot.Constants.Elevator.kMaxVelocityMetersPerSecond;
import static frc.robot.Constants.Elevator.kMinHeightMeters;
import static frc.robot.Constants.Elevator.kMotor;
import static frc.robot.Constants.Elevator.kP;
import static frc.robot.Constants.Elevator.kS;
import static frc.robot.Constants.Elevator.kV;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * An elevator that moves to a height with a motion profile, PID, and feedforward.
 *
 * <ul>
 *   <li>The <b>motion profile</b> ({@link TrapezoidProfile}) plans a smooth move: speed up, cruise,
 *       slow down. The controller follows that plan instead of jumping straight to the goal.
 *   <li><b>Feedforward</b> supplies the voltage the plan needs: {@code kG} to hold the carriage up
 *       against gravity, plus {@code kV} times the planned speed.
 *   <li><b>Feedback</b> (PID) corrects for whatever the feedforward gets wrong.
 * </ul>
 *
 * <p>As a <b>subsystem</b> ({@link SubsystemBase}), it runs one command at a time, and the {@link
 * edu.wpi.first.wpilibj2.command.CommandScheduler} calls {@link #periodic()} every 20 ms. Commands
 * only set the goal; {@code periodic()} does the steering, so the elevator keeps holding its
 * height even when no command is running.
 *
 * <p>In this lesson PathPlanner reaches it too: the {@code ScorePosition}, {@code IntakePosition}
 * and {@code Stow} named commands in {@code RobotContainer} are built from {@link #moveTo}. Because
 * {@code moveTo} ends when the carriage arrives, an auto waits for it before its next step.
 */
public class Elevator extends SubsystemBase {
  // The physics model standing in for the real motors, gearbox and carriage. On a real robot this
  // would be a motor controller and an encoder instead.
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

  // PID plus a motion profile in one object: kP, kI = 0, kD = 0, and the speed limits.
  private final ProfiledPIDController controller =
      new ProfiledPIDController(
          kP,
          0.0,
          0.0,
          new TrapezoidProfile.Constraints(
              kMaxVelocityMetersPerSecond, kMaxAccelerationMetersPerSecondSquared));

  /** The voltage periodic() decided on; simulationPeriodic() feeds it to the simulator. */
  private double volts = 0.0;

  // NetworkTables topics under /Elevator/, graphed on AdvantageScope's Elevator tab.
  private final NetworkTable table = NetworkTableInstance.getDefault().getTable("Elevator");
  private final DoublePublisher heightPublisher = table.getDoubleTopic("Height").publish();
  private final DoublePublisher setpointPublisher = table.getDoubleTopic("Setpoint").publish();
  private final DoublePublisher goalPublisher = table.getDoubleTopic("Goal").publish();
  private final DoublePublisher voltsPublisher = table.getDoubleTopic("Volts").publish();

  public Elevator() {
    // "At the goal" means within 2 cm.
    controller.setTolerance(0.02);
    // Start the plan from where the carriage is, and hold it there until told otherwise.
    controller.reset(getHeightMeters());
    controller.setGoal(getHeightMeters());
  }

  /** How high the carriage is, in meters. */
  public double getHeightMeters() {
    return sim.getPositionMeters();
  }

  /** Whether the elevator has reached its goal height. */
  public boolean atGoal() {
    return controller.atGoal();
  }

  /**
   * A command that moves to {@code meters} and finishes when it gets there.
   *
   * <p>{@code runOnce} makes a command that sets the goal and ends straight away; it also tells the
   * scheduler this command uses the elevator. {@code andThen(waitUntil(...))} keeps the command
   * going until the carriage arrives, so a {@code sequence} waits for it before moving on.
   */
  public Command moveTo(double meters) {
    // Never ask for a height the elevator can't reach.
    double goal = MathUtil.clamp(meters, kMinHeightMeters, kMaxHeightMeters);
    return runOnce(() -> controller.setGoal(goal))
        .andThen(Commands.waitUntil(this::atGoal))
        .withName("Elevator to " + goal + " m");
  }

  /** Every 20 ms, in every mode: decide the motor voltage and publish what happened. */
  @Override
  public void periodic() {
    double height = getHeightMeters();
    if (DriverStation.isDisabled()) {
      // Disabled: the motors are off. Restart the plan from wherever the carriage ends up.
      controller.reset(height);
      controller.setGoal(height);
      volts = 0.0;
    } else {
      // Feedback: calculate() advances the profile one step and returns kP x (setpoint - height).
      double feedback = controller.calculate(height);
      // Where the profile says to be right now, and how fast to be going.
      TrapezoidProfile.State setpoint = controller.getSetpoint();
      // Feedforward: the voltage that plan needs if the model were perfect.
      double feedforward = kS * Math.signum(setpoint.velocity) + kG + kV * setpoint.velocity;
      // A battery gives about 12 V, so never ask for more.
      volts = MathUtil.clamp(feedforward + feedback, -12.0, 12.0);
    }

    heightPublisher.set(height);
    setpointPublisher.set(controller.getSetpoint().position);
    goalPublisher.set(controller.getGoal().position);
    voltsPublisher.set(volts);
  }

  /** Simulation only: apply the voltage to the physics model and step it forward 20 ms. */
  @Override
  public void simulationPeriodic() {
    sim.setInputVoltage(volts);
    sim.update(TimedRobot.kDefaultPeriod);
  }
}
