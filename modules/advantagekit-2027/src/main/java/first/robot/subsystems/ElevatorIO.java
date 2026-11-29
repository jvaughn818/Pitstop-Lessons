// Pitstop training lesson: Logging and Replay with AdvantageKit (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import org.littletonrobotics.junction.AutoLog;

/**
 * Everything the elevator subsystem knows about its hardware, behind one interface.
 *
 * <p>This is AdvantageKit's <b>IO layer</b>. The subsystem never talks to a motor or a simulator
 * directly; it talks to an {@code ElevatorIO}. Which one it gets depends on where the code runs:
 *
 * <ul>
 *   <li>on a real robot, an {@code ElevatorIOTalonFX} (or SPARK MAX...) that talks to hardware;
 *   <li>in simulation, {@link ElevatorIOSim}, a physics model;
 *   <li>in replay, an empty {@code new ElevatorIO() {}} that does nothing, because every input
 *       comes from the log file instead.
 * </ul>
 *
 * <p>Splitting the code this way is what makes replay possible: the subsystem's logic only sees
 * {@link ElevatorIOInputs}, so feeding it inputs from a log runs exactly the same logic again.
 */
public interface ElevatorIO {
  /**
   * What the hardware measured this loop. {@code @AutoLog} makes AdvantageKit generate {@code
   * ElevatorIOInputsAutoLogged} when the code compiles: a copy of this class that knows how to
   * write every field to the log and read it back during replay.
   */
  @AutoLog
  class ElevatorIOInputs {
    public double heightMeters = 0.0;
    public double velocityMetersPerSecond = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  /** Fill {@code inputs} with the latest measurements. Called once at the start of every loop. */
  default void updateInputs(ElevatorIOInputs inputs) {}

  /** Drive the motor with this many volts. */
  default void setVoltage(double volts) {}
}
