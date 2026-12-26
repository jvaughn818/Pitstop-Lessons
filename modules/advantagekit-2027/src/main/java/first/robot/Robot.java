// Pitstop training lesson: Logging and Replay with AdvantageKit (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

// Changed in 2027: the command library is org.wpilib.command2 (was
// edu.wpi.first.wpilibj2.command).
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * The robot's lifecycle, as in every lesson, plus AdvantageKit's logger.
 *
 * <p>The class extends AdvantageKit's {@link LoggedRobot} instead of WPILib's {@code TimedRobot}.
 * (Changed in 2027: AdvantageKit's 2027 build, 27.0.0-beta-1, is built on WPILib 2027's {@code
 * org.wpilib.framework} classes; the API this lesson uses is the same as 2026's, except the
 * auto chooser in {@link RobotContainer}.)
 * It works the same way (the same {@code ...Start()} and {@code ...Periodic()} methods every 20
 * ms), but it also saves and restores everything the logger needs at the start and end of each
 * loop. In replay it doesn't wait 20 ms between loops: it runs through the log as fast as it can.
 *
 * <p>The constructor decides where the log goes, depending on {@link Constants#currentMode()}.
 */
public class Robot extends LoggedRobot {
  private final RobotContainer robotContainer;

  /** The autonomous routine that is running, so Teleop can cancel it. */
  private Command autonomousCommand;

  public Robot() {
    // A "receiver" is somewhere the log goes. Each loop, the logger sends one table of every
    // input and output to all of them.
    switch (Constants.currentMode()) {
      case REAL:
        // A file in the robot's log folder, and live over NetworkTables for AdvantageScope.
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case SIM:
        // A file in the project's logs/ folder (a new one every Start), and live.
        // Changed in 2027: AdvantageKit compresses logs (.wpilogxz) unless told not to. Stop ends
        // the program before it can finish a compressed file, so simulation writes plain .wpilog.
        Logger.addDataReceiver(new WPILOGWriter("logs").withNoCompression());
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case REPLAY:
        // TRY IT: click Start, drive a little, click Stop, then run ./gradlew replay in the
        // terminal and open the _sim log with AdvantageScope's File, Open Log.
        // ./gradlew replay: read every input from a log, run the code as fast as possible, and
        // write what it does to a copy ending in _sim. Nothing is published live.
        setUseTiming(false);
        // The log ./gradlew replay chose (it sets AKIT_LOG_PATH).
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }

    // Start logging. Nothing may be logged before this, and no receivers added after it.
    Logger.start();

    // Building the container builds the whole robot: subsystems, buttons and autos.
    robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    // The scheduler runs each subsystem's periodic() (which logs its inputs and outputs), checks
    // the buttons, and runs one step of every scheduled command.
    CommandScheduler.getInstance().run();
    robotContainer.robotPeriodic();
  }

  // Changed in 2027: autonomousStart() (was autonomousInit()), and likewise teleopStart().
  @Override
  public void autonomousStart() {
    // Start whichever routine was picked in the Driver Station's Auto tab.
    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  // Empty on purpose: the commands do the work, so these modes need nothing extra.
  @Override
  public void disabledPeriodic() {}

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopPeriodic() {}

  // The IO classes step the simulators themselves, in updateInputs().
  @Override
  public void simulationPeriodic() {}

  @Override
  public void teleopStart() {
    // Stop the autonomous routine when the driver takes over.
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
  }

  // Changed in 2027: Test mode is called Utility mode, so testInit() became utilityStart().
  @Override
  public void utilityStart() {
    // Utility mode starts with nothing running.
    CommandScheduler.getInstance().cancelAll();
  }
}
