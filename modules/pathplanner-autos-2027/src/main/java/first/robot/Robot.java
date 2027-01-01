// Pitstop training lesson: PathPlanner Autos (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

// Changed in 2027: the command library is org.wpilib.command2 (was
// edu.wpi.first.wpilibj2.command), and TimedRobot is in org.wpilib.framework.
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.framework.TimedRobot;

/**
 * The robot's lifecycle: what happens when it turns on, every 20 ms, and when the Driver Station
 * switches between Disabled, Autonomous, Teleop and Utility.
 *
 * <p>In a <b>command-based</b> project this class stays small. It runs the {@link
 * CommandScheduler} and hands everything else to {@link RobotContainer}. You should not need to
 * edit this file: the drivetrain, elevator, arm and intake live in {@code subsystems/}, and the
 * controls and autonomous routines live in {@link RobotContainer}.
 *
 * <p>{@link TimedRobot} calls the methods below for you. Each mode has an {@code ...Init()} method
 * (once, when the mode starts) and a {@code ...Periodic()} method (every 20 ms while it lasts).
 */
public class Robot extends TimedRobot {
  private final RobotContainer robotContainer;

  /** The autonomous routine that is running, so Teleop can cancel it. */
  private Command autonomousCommand;

  public Robot() {
    // Building the container builds the whole robot: subsystems, buttons and autos.
    robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    // The heart of command-based code, run every 20 ms in every mode. The scheduler:
    //   1. runs each subsystem's periodic() (and simulationPeriodic() in simulation),
    //   2. checks the buttons and triggers and starts any command they ask for,
    //   3. runs one step of every command that is scheduled, and ends the ones that are done.
    CommandScheduler.getInstance().run();
    // Then the parts that aren't subsystems: the mechanism drawing and the game's score.
    robotContainer.robotPeriodic();
  }

  @Override
  public void autonomousInit() {
    // Start whichever routine was picked in the Driver Station's Auto tab.
    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  // Empty on purpose: the commands do the work, so these modes need nothing extra. Overriding
  // them stops WPILib printing "Default ...Periodic() method... Override me!".
  @Override
  public void disabledPeriodic() {}

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopInit() {
    // Stop the autonomous routine when the driver takes over.
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
  }

  // Changed in 2027: Test mode is called Utility mode, so testInit() became utilityInit().
  @Override
  public void utilityInit() {
    // Utility mode (called Test mode before 2027) starts with no commands running.
    CommandScheduler.getInstance().cancelAll();
  }

  // Empty on purpose, like WPILib's templates: without it WPILib prints
  // "Default simulationPeriodic() method... Override me!" at startup.
  @Override
  public void simulationPeriodic() {}
}
