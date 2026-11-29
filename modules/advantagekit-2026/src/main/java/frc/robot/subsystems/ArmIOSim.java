// Pitstop training lesson: Logging and Replay with AdvantageKit (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.subsystems;

import static frc.robot.Constants.Arm.kGearing;
import static frc.robot.Constants.Arm.kLengthMeters;
import static frc.robot.Constants.Arm.kMassKg;
import static frc.robot.Constants.Arm.kMaxAngleRadians;
import static frc.robot.Constants.Arm.kMinAngleRadians;
import static frc.robot.Constants.Arm.kMotor;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

/** The simulated arm: WPILib's physics model behind the {@link ArmIO} interface. */
public class ArmIOSim implements ArmIO {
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

  private double appliedVolts = 0.0;

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    sim.setInputVoltage(appliedVolts);
    sim.update(TimedRobot.kDefaultPeriod);
    inputs.angleRadians = sim.getAngleRads();
    inputs.velocityRadiansPerSecond = sim.getVelocityRadPerSec();
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = sim.getCurrentDrawAmps();
  }

  @Override
  public void setVoltage(double volts) {
    appliedVolts = MathUtil.clamp(volts, -12.0, 12.0);
  }
}
