// Pitstop training lesson: Logging and Replay with AdvantageKit (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import org.littletonrobotics.junction.AutoLog;

/** The arm's IO layer: the same pattern as {@link ElevatorIO}. Read that one first. */
public interface ArmIO {
  @AutoLog
  class ArmIOInputs {
    public double angleRadians = 0.0;
    public double velocityRadiansPerSecond = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  default void updateInputs(ArmIOInputs inputs) {}

  default void setVoltage(double volts) {}
}
