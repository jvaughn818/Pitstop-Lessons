// Pitstop training lesson: PathPlanner Autos (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Elevator.kCarriageMassKg;
import static first.robot.Constants.Elevator.kDrumRadiusMeters;
import static first.robot.Constants.Elevator.kG;
import static first.robot.Constants.Elevator.kGearing;
import static first.robot.Constants.Elevator.kMaxAccelerationMetersPerSecondSquared;
import static first.robot.Constants.Elevator.kMaxHeightMeters;
import static first.robot.Constants.Elevator.kMaxVelocityMetersPerSecond;
import static first.robot.Constants.Elevator.kMinHeightMeters;
import static first.robot.Constants.Elevator.kMotor;
import static first.robot.Constants.Elevator.kP;
import static first.robot.Constants.Elevator.kS;
import static first.robot.Constants.Elevator.kV;

// Changed in 2027: WPILib's classes moved to org.wpilib.* packages (was edu.wpi.first.*), and
// the command library is org.wpilib.command2.
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;
// Changed in 2027: RobotState answers "is the robot disabled?" (was DriverStation).
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.TimedRobot;
import org.wpilib.simulation.ElevatorSim;
// Changed in 2027: Telemetry.log() replaces the NetworkTables publishers 2026 set up by hand.
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;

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
 * <p>The same elevator as lesson 3. As a <b>subsystem</b> ({@link SubsystemBase}) it runs one
 * command at a time, and the {@link org.wpilib.command2.CommandScheduler} calls {@link
 * #periodic()} every 20 ms. Commands only set the goal; {@code periodic()} does the steering, so
 * the elevator keeps holding its height even when no command is running. {@link
 * first.robot.RobotContainer} pairs it with the {@link Arm} to make the stow, intake and score
 * positions.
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

  public Elevator() {
    // "At the goal" means within 2 cm.
    controller.setTolerance(0.02);
    // Start the plan from where the carriage is, and hold it there until told otherwise.
    controller.reset(getHeightMeters());
    controller.setGoal(getHeightMeters());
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
    // Changed in 2027: getPosition() (was getPositionMeters()). Still meters.
    return sim.getPosition();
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
   * going until the carriage arrives, so a {@code parallel} or {@code sequence} waits for it.
   */
  public Command moveTo(double meters) {
    // Never ask for a height the elevator can't reach.
    // Changed in 2027: WPILib's MathUtil has no clamp, so this uses Java's own Math.clamp.
    double goal = Math.clamp(meters, kMinHeightMeters, kMaxHeightMeters);
    return runOnce(() -> controller.setGoal(goal))
        .andThen(Commands.waitUntil(this::atGoal))
        .withName("Elevator to " + goal + " m");
  }

  /** Every 20 ms, in every mode: decide the motor voltage and publish what happened. */
  @Override
  public void periodic() {
    double height = getHeightMeters();
    // Changed in 2027: RobotState.isDisabled() (was DriverStation.isDisabled()).
    if (RobotState.isDisabled()) {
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
      volts = Math.clamp(feedforward + feedback, -12.0, 12.0);
    }

    // Changed in 2027: one Telemetry.log() call per value, under /Telemetry/Elevator/, instead
    // of a DoublePublisher field for each topic.
    Telemetry.log("Elevator/Height", height);
    Telemetry.log("Elevator/Setpoint", controller.getSetpoint().position);
    Telemetry.log("Elevator/Goal", controller.getGoal().position);
    Telemetry.log("Elevator/Volts", volts);
  }

  /** Simulation only: apply the voltage to the physics model and step it forward 20 ms. */
  @Override
  public void simulationPeriodic() {
    sim.setInputVoltage(volts);
    // Changed in 2027: TimedRobot.DEFAULT_PERIOD (was kDefaultPeriod).
    sim.update(TimedRobot.DEFAULT_PERIOD);
  }
}
