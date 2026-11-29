// Pitstop training lesson: Robot Starter
// Owner: Pitstop | Author: jvaughn818

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * Values that describe the robot, kept in one place so every file reads the same number.
 *
 * <p>In this starter the only setting is which mode AdvantageKit runs in. {@link Robot} reads
 * {@link #currentMode} once at start-up to decide where the log data goes. As your robot grows,
 * add a nested class here for each part (for example {@code public static final class Drive}) and
 * put its motor IDs, speeds and gains inside, instead of typing numbers straight into your code.
 */
public final class Constants {
  // Which mode to use when the code is NOT on a real robot. Pitstop always runs in simulation, so
  // leave this as SIM. REPLAY re-runs your code against a log file saved from a real match, which
  // you need to have first.
  public static final Mode simMode = Mode.SIM;

  // On a real roboRIO this is always REAL; anywhere else (like Pitstop) it is simMode.
  // isReal() is asked once, when the class loads, because the answer can't change mid-run.
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  /** The three ways AdvantageKit can run. An enum is a type with a fixed list of values. */
  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
}
