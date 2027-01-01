// Pitstop training lesson: Robot Starter (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

// Changed in 2027: the command library is org.wpilib.command2, a vendor library
// (vendordeps/CommandsV2.json) (was edu.wpi.first.wpilibj2.command).
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
// Changed in 2027: Robot extends WPILib's TimedRobot from org.wpilib.framework (was
// AdvantageKit's LoggedRobot, with its Logger setup in the constructor).
import org.wpilib.framework.TimedRobot;

/**
 * The robot's lifecycle: what happens when it turns on, every 20 ms, and when the Driver Station
 * switches between Disabled, Autonomous, Teleop and Utility. {@link Main} creates this class, and
 * this class creates {@link RobotContainer}, where your code lives.
 *
 * <p>In a <b>command-based</b> project this class stays small. It runs the {@link
 * CommandScheduler} and hands everything else to {@link RobotContainer}. You should not need to
 * edit this file -- write your robot logic in {@link RobotContainer} instead.
 *
 * <p>{@link TimedRobot} calls the methods below for you. Each mode has an {@code ...Init()} method
 * (once, when the mode starts), an {@code ...Exit()} method (once, when it ends) and a {@code
 * ...Periodic()} method (every 20 ms while it lasts).
 */
public class Robot extends TimedRobot {
  private final RobotContainer robotContainer;

  // The autonomous routine that is running, kept so autonomousEnd() can stop it.
  private Command autonomousCommand;

  public Robot() {
    // Building the container builds the whole robot, including the auto chooser.
    // Changed in 2027: no logging setup is needed here; WPILib's Telemetry publishes values on
    // its own (was AdvantageKit's Logger.addDataReceiver(...) and Logger.start(), with the mode
    // picked in Constants.java).
    robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    // Run the command scheduler so subsystems and commands you add keep working. Every 20 ms, in
    // every mode, the scheduler:
    //   1. runs each subsystem's periodic(),
    //   2. checks the buttons and starts any command a button press asks for,
    //   3. runs one step of every command that is scheduled, and ends the ones that are done.
    // Changed in 2027: this starter runs the scheduler here in Robot (2026's starter ran it at
    // the top of RobotContainer.robotPeriodic()).
    CommandScheduler.getInstance().run();
    robotContainer.robotPeriodic();
  }

  @Override
  public void autonomousStart() {
    // Runs whichever routine is selected in the Driver Station's Auto tab. Scheduling only hands
    // the command to the scheduler; it actually runs a step at a time in robotPeriodic().
    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  @Override
  public void autonomousEnd() {
    // Auto is over (disabled, or the driver switched mode): stop the routine if it is still going,
    // so it doesn't keep moving the robot in Teleop.
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
  }

  // Changed in 2027: Test mode is called Utility mode, so testInit() became utilityStart().
  @Override
  public void utilityStart() {
    // Utility mode (called Test mode before 2027) starts with no commands running.
    CommandScheduler.getInstance().cancelAll();
  }

  // Empty on purpose, like WPILib's templates: without it WPILib prints
  // "Default simulationPeriodic() method... Override me!" at startup.
  @Override
  public void simulationPeriodic() {}
}
