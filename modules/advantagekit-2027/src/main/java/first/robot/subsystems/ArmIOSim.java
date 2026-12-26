// Pitstop training lesson: Logging and Replay with AdvantageKit (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Arm.kGearing;
import static first.robot.Constants.Arm.kLengthMeters;
import static first.robot.Constants.Arm.kMassKg;
import static first.robot.Constants.Arm.kMaxAngleRadians;
import static first.robot.Constants.Arm.kMinAngleRadians;
import static first.robot.Constants.Arm.kMotor;

import org.wpilib.framework.TimedRobot;
import org.wpilib.simulation.SingleJointedArmSim;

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
    sim.update(TimedRobot.DEFAULT_PERIOD);
    // Changed in 2027: getAngle() and getVelocity() (were getAngleRads() and
    // getVelocityRadPerSec()). Still radians.
    inputs.angleRadians = sim.getAngle();
    inputs.velocityRadiansPerSecond = sim.getVelocity();
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = sim.getMotorCurrent(); // Changed in 2027: was getCurrentDrawAmps()
  }

  @Override
  public void setVoltage(double volts) {
    appliedVolts = Math.clamp(volts, -12.0, 12.0);
  }
}
