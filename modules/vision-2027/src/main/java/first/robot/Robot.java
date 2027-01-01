// Pitstop training lesson: Vision: AprilTags and Pose Estimation (2027 / SystemCore)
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
 * CommandScheduler} and hands everything else to {@link RobotContainer}, which owns the
 * drivetrain, the vision subsystem, the controls and the autonomous routines. You should not need
 * to edit this file.
 *
 * <p>{@link TimedRobot} calls the methods below for you. Each mode has an {@code ...Init()} method
 * (once, when the mode starts) and a {@code ...Periodic()} method (every 20 ms while it lasts).
 */
public class Robot extends TimedRobot {
  private final RobotContainer robotContainer;

  /** The autonomous routine that is running, so Teleop can cancel it. */
  private Command autonomousCommand;

  public Robot() {
    // Building the container builds the whole robot: drivetrain, camera, controls and autos.
    robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    // The heart of command-based code, run every 20 ms in every mode. The scheduler:
    //   1. runs each subsystem's periodic() (and simulationPeriodic() in simulation): here the
    //      drivetrain updates its pose estimate and Vision hands it what the camera saw,
    //   2. checks the buttons and starts any command a button press asks for,
    //   3. runs one step of every command that is scheduled, and ends the ones that are done.
    CommandScheduler.getInstance().run();
  }

  @Override
  public void autonomousStart() {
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
  public void teleopStart() {
    // Stop the autonomous routine when the driver takes over.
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
