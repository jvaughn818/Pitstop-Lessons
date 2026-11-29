// Pitstop training lesson: Logging and Replay with AdvantageKit (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.subsystems;

import static frc.robot.Constants.Elevator.kCarriageMassKg;
import static frc.robot.Constants.Elevator.kDrumRadiusMeters;
import static frc.robot.Constants.Elevator.kGearing;
import static frc.robot.Constants.Elevator.kMaxHeightMeters;
import static frc.robot.Constants.Elevator.kMinHeightMeters;
import static frc.robot.Constants.Elevator.kMotor;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;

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
    sim.update(TimedRobot.kDefaultPeriod);
    inputs.heightMeters = sim.getPositionMeters();
    inputs.velocityMetersPerSecond = sim.getVelocityMetersPerSecond();
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = sim.getCurrentDrawAmps();
  }

  @Override
  public void setVoltage(double volts) {
    // A battery gives about 12 V, so never ask for more.
    appliedVolts = MathUtil.clamp(volts, -12.0, 12.0);
  }
}
