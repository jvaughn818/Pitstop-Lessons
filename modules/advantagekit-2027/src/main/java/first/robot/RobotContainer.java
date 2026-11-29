// Pitstop training lesson: Logging and Replay with AdvantageKit (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

import static first.robot.Constants.Controls.kDriverControllerPort;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import first.robot.subsystems.Arm;
import first.robot.subsystems.ArmIO;
import first.robot.subsystems.ArmIOSim;
import first.robot.subsystems.Elevator;
import first.robot.subsystems.ElevatorIO;
import first.robot.subsystems.ElevatorIOSim;
// Changed in 2027: AdvantageKit's chooser is LoggedNetworkChooser (was LoggedDashboardChooser),
// publishing a WPILib 2027 Selectable, with add() and addDefault() as Selectable has.
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;

/**
 * Wires the robot together. Read this file first: it shows every part of the robot and how the
 * driver controls it.
 *
 * <ul>
 *   <li><b>Subsystems</b> are the robot's mechanisms ({@link Elevator}, {@link Arm}). Each one
 *       reaches its hardware through an <b>IO</b> object, which this class picks for the mode.
 *   <li><b>Commands</b> are actions ("move the elevator to 0.7 m"). Subsystems hand them out, and
 *       this class combines them into bigger ones, like a whole scoring position.
 *   <li><b>Triggers</b> start commands. Here they are controller buttons; {@code onTrue} means
 *       "start this command when the button is pressed".
 * </ul>
 *
 * <p>This is the file to change when you add a position or a new auto.
 */
public class RobotContainer {
  // One of each subsystem, created once and shared by every command that uses it.
  private final Elevator elevator;
  private final Arm arm;
  private final MechanismView view = new MechanismView();

  // The driver's gamepad. "Command" in the name means its buttons can start commands directly.
  private final CommandXboxController driver = new CommandXboxController(kDriverControllerPort);

  // The list of autonomous routines shown in the Driver Station's Auto tab. AdvantageKit's
  // LoggedNetworkChooser logs which routine was picked, so replay picks the same one; WPILib's
  // own Selectable isn't logged, and replay would run the default instead.
  private final LoggedNetworkChooser<Command> autoChooser =
      new LoggedNetworkChooser<>("/Tunables/Auto choices");

  public RobotContainer() {
    // The IO layer: simulated hardware in simulation, nothing at all in replay (every input
    // comes from the log). A real robot would get its motor controller classes here, for
    // example new ElevatorIOTalonFX().
    switch (Constants.currentMode()) {
      case SIM:
        elevator = new Elevator(new ElevatorIOSim());
        arm = new Arm(new ArmIOSim());
        break;
      default:
        // REPLAY, and REAL until this robot has hardware IO classes.
        elevator = new Elevator(new ElevatorIO() {});
        arm = new Arm(new ArmIO() {});
        break;
    }
    configureButtons();
    configureAutos();
  }

  /**
   * Move the elevator and the arm to a position together; finishes when both get there.
   *
   * <p>{@code Commands.parallel} runs both commands at the same time and finishes when the slower
   * one does. {@code Commands.sequence} (used in the autos below) runs commands one after another.
   */
  private Command position(double heightMeters, double armDegrees) {
    return Commands.parallel(elevator.moveTo(heightMeters), arm.moveTo(armDegrees));
  }

  // The four scoring positions. Each call builds a fresh command, so the same position can be
  // used by a button and by an auto without the two getting in each other's way.
  private Command stow() {
    return position(0.0, -60.0);
  }

  private Command low() {
    return position(0.3, 0.0);
  }

  private Command mid() {
    return position(0.7, 30.0);
  }

  private Command high() {
    return position(1.15, 60.0);
  }

  /**
   * In Teleop: A (K key) stows, B (L) goes low, X (J) mid, and Y (I) high. Hold Teleop and press
   * them in any order.
   *
   * <p>Pressing a new button while the mechanism is still moving interrupts the old command: both
   * use the elevator and the arm, and a subsystem runs one command at a time.
   */
  private void configureButtons() {
    driver.a().onTrue(stow());
    driver.b().onTrue(low());
    driver.x().onTrue(mid());
    driver.y().onTrue(high());
    // TRY IT: add a fifth position on the right bumper (U key) with driver.rightBumper().
  }

  /** Autonomous routines. Pick one in the Driver Station's Auto tab, then enable Auto. */
  private void configureAutos() {
    autoChooser.addDefault("Do nothing", Commands.none());
    autoChooser.add(
        "Score high, then stow", Commands.sequence(high(), Commands.waitSeconds(1.0), stow()));
    autoChooser.add(
        "Visit every position",
        Commands.sequence(
            low(),
            Commands.waitSeconds(0.5),
            mid(),
            Commands.waitSeconds(0.5),
            high(),
            Commands.waitSeconds(0.5),
            stow()));
    // LoggedNetworkChooser publishes itself under /Tunables/Auto choices, where WPILib 2027's
    // own Tunables.publish() would put it, which is what makes it appear in the Driver
    // Station's Auto tab.
  }

  /** Called every loop by {@link Robot}. */
  public void robotPeriodic() {
    view.update(elevator, arm);
  }

  /** The routine picked in the Auto tab. */
  public Command getAutonomousCommand() {
    // A command can only be scheduled once. asProxy() wraps it so the same routine can run again
    // the next time Auto is enabled.
    return autoChooser.get().asProxy();
  }
}
