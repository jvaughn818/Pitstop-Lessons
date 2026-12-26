// Pitstop training lesson: Logging and Replay with AdvantageKit (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Elevator.kCarriageMassKg;
import static first.robot.Constants.Elevator.kDrumRadiusMeters;
import static first.robot.Constants.Elevator.kGearing;
import static first.robot.Constants.Elevator.kMaxHeightMeters;
import static first.robot.Constants.Elevator.kMinHeightMeters;
import static first.robot.Constants.Elevator.kMotor;

import org.wpilib.framework.TimedRobot;
import org.wpilib.simulation.ElevatorSim;

/** The simulated elevator: WPILib's physics model behind the {@link ElevatorIO} interface. */
public class ElevatorIOSim implements ElevatorIO {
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

  private double appliedVolts = 0.0;

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    // Step the physics 20 ms with the voltage from last loop, then report what happened. A real
    // IO class would read its motor controller here instead.
    sim.setInputVoltage(appliedVolts);
    sim.update(TimedRobot.DEFAULT_PERIOD);
    // Changed in 2027: getPosition() and getVelocity() (were getPositionMeters() and
    // getVelocityMetersPerSecond()). Still meters.
    inputs.heightMeters = sim.getPosition();
    inputs.velocityMetersPerSecond = sim.getVelocity();
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = sim.getMotorCurrent(); // Changed in 2027: was getCurrentDrawAmps()
  }

  @Override
  public void setVoltage(double volts) {
    // A battery gives about 12 V, so never ask for more.
    appliedVolts = Math.clamp(volts, -12.0, 12.0);
  }
}
