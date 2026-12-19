// Pitstop training lesson: Swerve Drive with Commands v3 (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

// Commands v3: the scheduler is org.wpilib.command3.Scheduler (was
// org.wpilib.command2.CommandScheduler).
import org.wpilib.command3.Scheduler;
import org.wpilib.framework.TimedRobot;

/**
 * The robot's lifecycle. With Commands v3 this class is even smaller than with v2: it runs the
 * scheduler every 20 ms, and the auto starts from a trigger in {@link RobotContainer}, so there
 * is no autonomousStart() or teleopStart() to write.
 *
 * <p>WPILib's own Commands v3 template uses {@code OpModeRobot} and op modes picked in the Driver
 * Station. This lesson keeps {@link TimedRobot}, like the Commands v2 lesson it rewrites, so
 * the only thing that changes is the command library.
 */
public class Robot extends TimedRobot {
  private final RobotContainer robotContainer;

  public Robot() {
    robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    // Every 20 ms, in every mode, the scheduler:
    //   1. stops commands that use a mechanism if the robot is disabled,
    //   2. runs the periodic callbacks (the drivetrain's odometry, logging and simulation),
    //   3. checks the triggers and starts the commands they ask for,
    //   4. starts default commands for mechanisms nothing else is using,
    //   5. runs every command until its next yield().
    Scheduler.getDefault().run();
  }

  // Empty on purpose: the commands do the work. Overriding these stops WPILib printing "Default
  // ...Periodic() method... Override me!".
  @Override
  public void disabledPeriodic() {}

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopPeriodic() {}

  // The drivetrain steps its own simulator in its periodic callback.
  @Override
  public void simulationPeriodic() {}
}
