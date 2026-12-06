// Pitstop training lesson: Commands v3: Elevator and Arm (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.mechanisms;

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

// Commands v3: Command, Mechanism and Scheduler come from org.wpilib.command3
// (vendordeps/CommandsV3.json). Commands v2 used Command and SubsystemBase from org.wpilib.command2.
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.telemetry.Telemetry;

/**
 * An elevator that moves to a height with a motion profile, PID, and feedforward. The control
 * recipe is the same as in the Mechanisms lesson; what changes is how the commands are written.
 *
 * <p>In Commands v3 a robot part is a <b>mechanism</b> ({@link Mechanism}, was a subsystem). Only
 * one command can use a mechanism at a time, just as before. Two things are different:
 *
 * <ul>
 *   <li><b>Commands are plain code that runs over time.</b> A v3 command is a method body with a
 *       loop in it. {@code coroutine.yield()} pauses it until the next 20 ms loop, so the code
 *       reads top to bottom instead of being split into initialize/execute/isFinished.
 *   <li><b>Mechanisms have no {@code periodic()}.</b> The commands do the steering, and a
 *       <b>default command</b> ({@link #hold()}) keeps steering toward the last goal when nothing
 *       else is running. Logging and the simulator run in a periodic callback added with {@link
 *       Scheduler#addPeriodic(Runnable)}.
 * </ul>
 */
public class Elevator implements Mechanism {
  // The physics model standing in for the real motors, gearbox and carriage.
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

  /** The voltage the last control step decided on; the simulator applies it. */
  private double volts = 0.0;

  public Elevator() {
    // "At the goal" means within 2 cm.
    controller.setTolerance(0.02);
    controller.reset(getHeightMeters());
    controller.setGoal(getHeightMeters());

    // Commands v3: whenever no other command uses the elevator, the scheduler runs this one.
    // (v2 needed no default command here, because periodic() steered all the time.)
    setDefaultCommand(hold());

    // Commands v3: mechanisms have no periodic(). A periodic callback runs every loop, in every
    // mode, and is the place for logging and the simulator. It must not move the mechanism;
    // that's what commands are for.
    Scheduler.getDefault().addPeriodic(this::update);
  }

  /** How high the carriage is, in meters. */
  public double getHeightMeters() {
    return sim.getPosition();
  }

  /** Whether the elevator has reached its goal height. */
  public boolean atGoal() {
    return controller.atGoal();
  }

  /**
   * A command that moves to {@code meters} and finishes when it gets there.
   *
   * <p>{@code run(...)} makes a command that uses this mechanism. Its body is ordinary code: set
   * the goal, then steer once per loop until the carriage arrives. Each {@code coroutine.yield()}
   * hands control back to the scheduler, and the loop carries on from there 20 ms later. When the
   * body returns, the command is finished. Every command needs a name, given with {@code
   * named(...)}.
   *
   * <p>Compare the v2 version: {@code runOnce(() -> setGoal(goal)).andThen(waitUntil(atGoal))}.
   */
  public Command moveTo(double meters) {
    // Never ask for a height the elevator can't reach.
    double goal = Math.clamp(meters, kMinHeightMeters, kMaxHeightMeters);
    return run(coroutine -> {
          controller.setGoal(goal);
          do {
            steer();
            coroutine.yield();
          } while (!atGoal());
        })
        .named("Elevator to " + goal + " m");
  }

  /**
   * The default command: keep steering toward the last goal, so the carriage holds its height.
   *
   * <p>{@code runRepeatedly} is shorthand for a loop that runs its body and yields, forever. The
   * priority is below the default, so any other elevator command can take over from it.
   */
  public Command hold() {
    return runRepeatedly(this::steer)
        .withPriority(Command.DEFAULT_PRIORITY - 1)
        .named("Elevator hold");
  }

  /** One step of the control loop: profile, feedforward and feedback. Only commands call it. */
  private void steer() {
    double height = getHeightMeters();
    // Feedback: calculate() advances the profile one step and returns kP x (setpoint - height).
    double feedback = controller.calculate(height);
    // Where the profile says to be right now, and how fast to be going.
    TrapezoidProfile.State setpoint = controller.getSetpoint();
    // Feedforward: the voltage that plan needs if the model were perfect.
    double feedforward = kS * Math.signum(setpoint.velocity) + kG + kV * setpoint.velocity;
    // A battery gives about 12 V, so never ask for more.
    volts = Math.clamp(feedforward + feedback, -12.0, 12.0);
  }

  /** Every loop, in every mode: log what happened and, in simulation, step the physics model. */
  private void update() {
    double height = getHeightMeters();
    if (RobotState.isDisabled()) {
      // Disabled: the scheduler has stopped every command that uses the elevator, and the motors
      // are off. Restart the plan from wherever the carriage ends up.
      controller.reset(height);
      controller.setGoal(height);
      volts = 0.0;
    }

    Telemetry.log("Elevator/Height", height);
    Telemetry.log("Elevator/Setpoint", controller.getSetpoint().position);
    Telemetry.log("Elevator/Goal", controller.getGoal().position);
    Telemetry.log("Elevator/Volts", volts);

    if (RobotBase.isSimulation()) {
      sim.setInputVoltage(volts);
      sim.update(TimedRobot.DEFAULT_PERIOD);
    }
  }
}
